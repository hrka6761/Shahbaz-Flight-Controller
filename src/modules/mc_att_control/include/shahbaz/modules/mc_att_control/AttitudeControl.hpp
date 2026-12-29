/**
 * @file AttitudeControl.hpp
 * @brief Tilt-priority quaternion attitude control with a shaped reference model.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/math/Quaternion.hpp"

namespace shahbaz::modules::mc_att_control {

/** @brief Gains and limits for the attitude loop; yaw is relative to initial heading. */
struct Config final {
    float kp{4.0F};
    float yaw_weight{0.3F};
    float rate_limit{3.0F};
    float reference_frequency{8.0F};
    float damping{1.0F};
    float maximum_dt_s{0.1F};

    [[nodiscard]] bool valid() const noexcept
    {
        return std::isfinite(kp) && kp > 0.0F &&
               std::isfinite(yaw_weight) && yaw_weight >= 0.0F &&
               yaw_weight <= 1.0F &&
               std::isfinite(rate_limit) && rate_limit > 0.0F &&
               std::isfinite(reference_frequency) && reference_frequency > 0.0F &&
               std::isfinite(damping) && damping > 0.0F &&
               std::isfinite(maximum_dt_s) && maximum_dt_s > 0.0F &&
               maximum_dt_s <= 0.5F;
    }
};

/**
 * @brief Brescianini-style tilt-priority attitude controller.
 *
 * The current and desired quaternions map body FRD to local NED. A shortest
 * rotation first aligns the current body-down axis with the desired body-down
 * axis. Only the remaining rotation around that aligned axis is yaw; its angle
 * is scaled by yaw_weight before the attitude error is formed. This preserves
 * roll/pitch authority even when the yaw error is large.
 *
 * Yaw is relative to the estimator's initial heading. It is not geographic
 * north or an absolute-heading measurement.
 */
class AttitudeControl final {
public:
    explicit AttitudeControl(const Config& config = {}) noexcept
        : config_(config)
    {
        valid_config_ = config_.valid();
    }

    [[nodiscard]] bool valid_config() const noexcept { return valid_config_; }

    [[nodiscard]] bool update(
        const msg::VehicleAttitude& current,
        const msg::VehicleAttitudeSetpoint& target,
        const float dt_s,
        const std::uint64_t now_us,
        msg::VehicleRatesSetpoint& output) noexcept
    {
        output = msg::VehicleRatesSetpoint{};
        if (!valid_config_ || !current.valid || !target.valid ||
            !std::isfinite(dt_s) || dt_s <= 0.0F ||
            dt_s > config_.maximum_dt_s ||
            !finite4(current.q) || !finite4(target.q_d) ||
            !finite4(current.delta_q_reset) ||
            (!std::isfinite(target.yaw_sp_move_rate_rad_s) &&
             !std::isnan(target.yaw_sp_move_rate_rad_s))) {
            return false;
        }

        math::Quatf attitude = from_array(current.q);
        math::Quatf desired = from_array(target.q_d);
        math::Quatf reset_delta = from_array(current.delta_q_reset);
        if (!attitude.normalize() || !desired.normalize() ||
            !reset_delta.normalize()) {
            return false;
        }
        canonicalize(attitude);
        canonicalize(desired);
        canonicalize(reset_delta);

        // Estimator reset deltas are event-like. Do not repeatedly apply the
        // same non-identity delta if the producer leaves it in a snapshot.
        if (!initialized_) {
            reference_ = attitude;
            reference_rate_ = {};
            last_reset_delta_ = reset_delta;
            initialized_ = true;
        } else if (!same_rotation(reset_delta, last_reset_delta_)) {
            reference_ = reset_delta * reference_;
            if (!reference_.normalize()) {
                return false;
            }
            canonicalize(reference_);
            last_reset_delta_ = reset_delta;
        }

        if (!propagate_reference(desired, dt_s)) {
            return false;
        }

        math::Quatf desired_tilt{};
        math::Quatf tilt_world{};
        if (!reduced_tilt_attitude(attitude, reference_, desired_tilt, tilt_world)) {
            return false;
        }

        // desired_tilt^-1 * reference is the residual rotation around the
        // aligned body-down axis. It is independent of the tilt vector.
        math::Quatf residual_yaw = desired_tilt.conjugate() * reference_;
        if (!residual_yaw.normalize()) {
            return false;
        }
        canonicalize(residual_yaw);
        const float yaw_error_rad = wrap_pi(
            2.0F * std::atan2(residual_yaw.z, residual_yaw.w));
        if (!std::isfinite(yaw_error_rad)) {
            return false;
        }

        // Tilt error is a shortest world-frame rotation from current body-down
        // to desired body-down. Express its rotation vector in current FRD.
        math::Vector3f tilt_rotation_world{};
        if (!rotation_vector(tilt_world, tilt_rotation_world)) {
            return false;
        }
        const math::Vector3f tilt_rotation_body =
            attitude.conjugate().rotate(tilt_rotation_world);
        if (!tilt_rotation_body.is_finite()) {
            return false;
        }
        math::Vector3f rate = limited(
            tilt_rotation_body * config_.kp, config_.rate_limit);
        if (!rate.is_finite()) {
            return false;
        }

        // Add yaw only after tilt has been allocated its full rate budget.
        // If the combined vector reaches the norm limit, clamp the yaw
        // increment into the remaining z-axis budget without scaling x/y tilt.
        float yaw_rate = config_.kp * config_.yaw_weight * yaw_error_rad;
        if (std::isfinite(target.yaw_sp_move_rate_rad_s)) {
            yaw_rate += target.yaw_sp_move_rate_rad_s;
        }
        if (!std::isfinite(yaw_rate)) {
            return false;
        }
        const float lateral_squared = rate.x * rate.x + rate.y * rate.y;
        const float remaining_squared =
            config_.rate_limit * config_.rate_limit - lateral_squared;
        if (!std::isfinite(remaining_squared) || remaining_squared < -1.0e-5F) {
            return false;
        }
        const float maximum_z = std::sqrt(std::max(0.0F, remaining_squared));
        rate.z = std::clamp(rate.z + yaw_rate, -maximum_z, maximum_z);
        if (!rate.is_finite()) {
            return false;
        }

        output.timestamp = now_us;
        output.timestamp_sample = current.timestamp_sample;
        output.roll_rad_s = rate.x;
        output.pitch_rad_s = rate.y;
        output.yaw_rad_s = rate.z;
        output.valid = true;
        return true;
    }

    /** @brief Reset the shaped reference to the next valid current attitude. */
    void reset() noexcept
    {
        reference_ = {};
        reference_rate_ = {};
        last_reset_delta_ = {};
        initialized_ = false;
    }

    [[nodiscard]] math::Quatf reference() const noexcept { return reference_; }
    [[nodiscard]] math::Vector3f reference_rate() const noexcept
    {
        return reference_rate_;
    }

private:
    static constexpr float kQuaternionEpsilon = 1.0e-7F;
    static constexpr float kPi = 3.14159265358979323846F;
    static constexpr float kTwoPi = 2.0F * kPi;

    [[nodiscard]] static bool finite4(const float values[4U]) noexcept
    {
        return std::isfinite(values[0U]) && std::isfinite(values[1U]) &&
               std::isfinite(values[2U]) && std::isfinite(values[3U]);
    }

    [[nodiscard]] static math::Quatf from_array(const float values[4U]) noexcept
    {
        return {values[0U], values[1U], values[2U], values[3U]};
    }

    static void canonicalize(math::Quatf& quaternion) noexcept
    {
        // At exactly 180 degrees w is zero; use a deterministic vector-sign
        // tie break so q and -q select the same path.
        bool negate = quaternion.w < -kQuaternionEpsilon;
        if (std::fabs(quaternion.w) <= kQuaternionEpsilon) {
            quaternion.w = 0.0F;
            if (std::fabs(quaternion.x) > kQuaternionEpsilon) {
                negate = quaternion.x < 0.0F;
            } else if (std::fabs(quaternion.y) > kQuaternionEpsilon) {
                negate = quaternion.y < 0.0F;
            } else {
                negate = quaternion.z < 0.0F;
            }
        }
        if (negate) {
            quaternion.w = -quaternion.w;
            quaternion.x = -quaternion.x;
            quaternion.y = -quaternion.y;
            quaternion.z = -quaternion.z;
        }
    }

    [[nodiscard]] static bool same_rotation(
        const math::Quatf& lhs, const math::Quatf& rhs) noexcept
    {
        const float dot = lhs.w * rhs.w + lhs.x * rhs.x +
                          lhs.y * rhs.y + lhs.z * rhs.z;
        return std::isfinite(dot) && std::fabs(dot) >= 1.0F - 1.0e-6F;
    }

    [[nodiscard]] static float wrap_pi(float angle) noexcept
    {
        if (!std::isfinite(angle)) {
            return msg::kInvalidFloat;
        }
        while (angle > kPi) {
            angle -= kTwoPi;
        }
        while (angle < -kPi) {
            angle += kTwoPi;
        }
        return angle;
    }

    [[nodiscard]] static math::Vector3f limited(
        const math::Vector3f& value, const float maximum) noexcept
    {
        const float magnitude = value.norm();
        if (!std::isfinite(magnitude)) {
            return {};
        }
        if (magnitude > maximum && magnitude > 0.0F) {
            return value * (maximum / magnitude);
        }
        return value;
    }

    [[nodiscard]] static bool rotation_between(
        const math::Vector3f& from,
        const math::Vector3f& to,
        math::Quatf& rotation) noexcept
    {
        const float cosine = std::clamp(from.dot(to), -1.0F, 1.0F);
        if (!std::isfinite(cosine)) {
            return false;
        }
        if (cosine >= 1.0F - 1.0e-6F) {
            rotation = {};
            return true;
        }
        if (cosine <= -1.0F + 1.0e-6F) {
            const math::Vector3f basis =
                std::fabs(from.x) < 0.8F
                    ? math::Vector3f{1.0F, 0.0F, 0.0F}
                    : math::Vector3f{0.0F, 1.0F, 0.0F};
            math::Vector3f axis = from.cross(basis);
            if (!axis.normalize()) {
                return false;
            }
            rotation = {0.0F, axis.x, axis.y, axis.z};
            canonicalize(rotation);
            return true;
        }

        const math::Vector3f cross = from.cross(to);
        const float scale = std::sqrt(2.0F * (1.0F + cosine));
        if (!std::isfinite(scale) || scale <= kQuaternionEpsilon) {
            return false;
        }
        rotation = {
            0.5F * scale,
            cross.x / scale,
            cross.y / scale,
            cross.z / scale
        };
        return rotation.normalize();
    }

    [[nodiscard]] static bool reduced_tilt_attitude(
        const math::Quatf& current,
        const math::Quatf& desired,
        math::Quatf& reduced,
        math::Quatf& tilt_world) noexcept
    {
        // Body +Z is down in FRD. Rotate current body-down in NED onto the
        // desired body-down vector using the shortest world-frame rotation.
        const math::Vector3f body_down{0.0F, 0.0F, 1.0F};
        const math::Vector3f current_down = current.rotate(body_down);
        const math::Vector3f desired_down = desired.rotate(body_down);
        tilt_world = {};
        if (!rotation_between(current_down, desired_down, tilt_world)) {
            return false;
        }
        reduced = tilt_world * current;
        if (!reduced.normalize()) {
            return false;
        }
        canonicalize(reduced);
        return true;
    }

    [[nodiscard]] static bool rotation_vector(
        const math::Quatf& quaternion,
        math::Vector3f& result) noexcept
    {
        math::Quatf error = quaternion;
        if (!error.normalize()) {
            return false;
        }
        canonicalize(error);
        const float vector_norm = std::sqrt(
            error.x * error.x + error.y * error.y + error.z * error.z);
        if (!std::isfinite(vector_norm)) {
            return false;
        }
        if (vector_norm <= kQuaternionEpsilon) {
            result = {};
            return true;
        }
        const float angle = 2.0F * std::atan2(vector_norm, error.w);
        const float scale = angle / vector_norm;
        result = {error.x * scale, error.y * scale, error.z * scale};
        return result.is_finite();
    }

    [[nodiscard]] bool propagate_reference(
        const math::Quatf& desired, const float dt_s) noexcept
    {
        // Keep the reference angular-rate state in local NED. The error
        // quaternion and its rotation vector are therefore world-frame, and
        // the delta quaternion is left-multiplied into body-to-world attitude.
        math::Quatf error = desired * reference_.conjugate();
        math::Vector3f error_rotation{};
        if (!rotation_vector(error, error_rotation)) {
            return false;
        }

        const float omega = config_.reference_frequency;
        const math::Vector3f acceleration =
            error_rotation * (omega * omega) -
            reference_rate_ * (2.0F * config_.damping * omega);
        if (!acceleration.is_finite()) {
            return false;
        }

        reference_rate_ += acceleration * dt_s;
        if (!reference_rate_.is_finite()) {
            return false;
        }
        reference_rate_ = limited(reference_rate_, config_.rate_limit);

        const float angular_speed = reference_rate_.norm();
        if (!std::isfinite(angular_speed)) {
            return false;
        }
        const float angle = angular_speed * dt_s;
        if (!std::isfinite(angle)) {
            return false;
        }
        if (angle > kQuaternionEpsilon) {
            const float half_angle = 0.5F * angle;
            const float scale = std::sin(half_angle) / angular_speed;
            const math::Quatf delta{
                std::cos(half_angle),
                reference_rate_.x * scale,
                reference_rate_.y * scale,
                reference_rate_.z * scale
            };
            reference_ = delta * reference_;
            if (!reference_.normalize()) {
                return false;
            }
            canonicalize(reference_);
        }
        return true;
    }

    Config config_{};
    math::Quatf reference_{};
    math::Quatf last_reset_delta_{};
    math::Vector3f reference_rate_{};
    bool valid_config_{false};
    bool initialized_{false};
};

} // namespace shahbaz::modules::mc_att_control
