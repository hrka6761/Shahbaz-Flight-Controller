/**
 * @file ControlMath.hpp
 * @brief Constrained thrust-vector to body attitude conversion.
 */
#pragma once
#include <cmath>
#include <cstdint>
#include "messages.hpp"
#include "shahbaz/math/Quaternion.hpp"

namespace shahbaz::modules::mc_pos_control {

class ControlMath final {
public:
    static constexpr float kEpsilon = 1.0e-7F;
    static constexpr float kHalfPi = 1.57079632679489661923F;

    [[nodiscard]] static bool limitTilt(
        math::Vector3f& thrust_ned, const float max_tilt_rad) noexcept
    {
        if (!thrust_ned.is_finite() || !std::isfinite(max_tilt_rad) ||
            max_tilt_rad < 0.0F || max_tilt_rad >= kHalfPi) {
            return false;
        }
        const float magnitude = thrust_ned.norm();
        if (!std::isfinite(magnitude) || magnitude <= kEpsilon ||
            thrust_ned.z >= -kEpsilon) {
            return false;
        }
        math::Vector3f body_down = thrust_ned * (-1.0F / magnitude);
        const float horizontal = std::hypot(body_down.x, body_down.y);
        if (!body_down.is_finite() || body_down.z <= 0.0F ||
            !std::isfinite(horizontal)) {
            return false;
        }
        const float tilt = std::atan2(horizontal, body_down.z);
        if (!std::isfinite(tilt)) {
            return false;
        }
        if (tilt > max_tilt_rad) {
            if (horizontal > kEpsilon) {
                const float scale = std::sin(max_tilt_rad) / horizontal;
                body_down.x *= scale;
                body_down.y *= scale;
            } else {
                body_down.x = 0.0F;
                body_down.y = 0.0F;
            }
            body_down.z = std::cos(max_tilt_rad);
            if (!body_down.normalize()) {
                return false;
            }
        }
        thrust_ned = body_down * (-magnitude);
        return thrust_ned.is_finite() && thrust_ned.z < 0.0F;
    }

    /**
     * @brief Convert a negative-z local-NED thrust vector to FRD setpoints.
     * q_d maps body FRD to local NED; the thrust vector is body -Z.
     */
    [[nodiscard]] static bool thrustToAttitude(
        const math::Vector3f& requested_thrust_ned,
        const float yaw_rad,
        const float max_tilt_rad,
        const std::uint64_t now_us,
        const std::uint64_t sample_time_us,
        const float yaw_rate_rad_s,
        msg::VehicleThrustSetpoint& thrust_body,
        msg::VehicleAttitudeSetpoint& attitude) noexcept
    {
        thrust_body = msg::VehicleThrustSetpoint{};
        attitude = msg::VehicleAttitudeSetpoint{};
        if (!std::isfinite(yaw_rad) ||
            (!std::isfinite(yaw_rate_rad_s) && !std::isnan(yaw_rate_rad_s)) ||
            now_us < sample_time_us) {
            return false;
        }
        math::Vector3f thrust_ned = requested_thrust_ned;
        if (!limitTilt(thrust_ned, max_tilt_rad)) {
            return false;
        }
        const float magnitude = thrust_ned.norm();
        if (!std::isfinite(magnitude) || magnitude <= kEpsilon) {
            return false;
        }
        math::Vector3f b3 = thrust_ned * (-1.0F / magnitude);
        if (!b3.normalize()) {
            return false;
        }
        const math::Vector3f heading_x{
            std::cos(yaw_rad), std::sin(yaw_rad), 0.0F};
        math::Vector3f b2 = b3.cross(heading_x);
        if (!b2.normalize()) {
            const math::Vector3f heading_y{
                -std::sin(yaw_rad), std::cos(yaw_rad), 0.0F};
            b2 = b3.cross(heading_y);
            if (!b2.normalize()) {
                return false;
            }
        }
        math::Vector3f b1 = b2.cross(b3);
        if (!b1.normalize()) {
            return false;
        }

        math::Dcmf dcm{};
        dcm(0U,0U)=b1.x; dcm(1U,0U)=b1.y; dcm(2U,0U)=b1.z;
        dcm(0U,1U)=b2.x; dcm(1U,1U)=b2.y; dcm(2U,1U)=b2.z;
        dcm(0U,2U)=b3.x; dcm(1U,2U)=b3.y; dcm(2U,2U)=b3.z;
        math::Quatf q = math::Quatf::from_dcm(dcm);
        if (!q.is_finite() || !q.normalize()) {
            return false;
        }

        thrust_body.timestamp = now_us;
        thrust_body.timestamp_sample = sample_time_us;
        thrust_body.xyz[0U] = 0.0F;
        thrust_body.xyz[1U] = 0.0F;
        thrust_body.xyz[2U] = -magnitude;
        thrust_body.valid = true;

        attitude.timestamp = now_us;
        attitude.timestamp_sample = sample_time_us;
        attitude.q_d[0U] = q.w;
        attitude.q_d[1U] = q.x;
        attitude.q_d[2U] = q.y;
        attitude.q_d[3U] = q.z;
        attitude.yaw_sp_move_rate_rad_s = yaw_rate_rad_s;
        attitude.valid = true;
        return true;
    }
};

} // namespace shahbaz::modules::mc_pos_control
