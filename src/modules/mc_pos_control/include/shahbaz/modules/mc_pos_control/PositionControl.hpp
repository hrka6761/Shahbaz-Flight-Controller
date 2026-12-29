/**
 * @file PositionControl.hpp
 * @brief NED vertical P/PID control, thrust limiting and takeoff integration hooks.
 */
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include "messages.hpp"
#include "shahbaz/math/Quaternion.hpp"
#include "shahbaz/modules/mc_pos_control/ControlMath.hpp"

namespace shahbaz::modules::mc_pos_control {

struct Config final {
    float kp_z{1.0F};
    float max_up_speed{1.0F};
    float max_down_speed{0.5F};
    float kp_vz{0.25F};
    float ki_vz{0.05F};
    float kd_vz{0.02F};
    float derivative_filter_tau_s{0.03F};
    float integral_limit{0.25F};
    float hover_thrust{0.5F};
    float thrust_min{0.1F};
    float thrust_max{0.9F};
    float horizontal_thrust_margin{0.1F};
    float max_tilt_rad{0.5F};
    float maximum_dt_s{0.1F};
    std::uint64_t maximum_position_age_us{100000U};

    [[nodiscard]] bool valid() const noexcept
    {
        constexpr float half_pi = 1.57079632679489661923F;
        const float effective_max = thrust_max - horizontal_thrust_margin;
        return std::isfinite(kp_z) && kp_z > 0.0F &&
            std::isfinite(max_up_speed) && max_up_speed > 0.0F &&
            std::isfinite(max_down_speed) && max_down_speed > 0.0F &&
            std::isfinite(kp_vz) && kp_vz > 0.0F &&
            std::isfinite(ki_vz) && ki_vz >= 0.0F &&
            std::isfinite(kd_vz) && kd_vz >= 0.0F &&
            std::isfinite(derivative_filter_tau_s) && derivative_filter_tau_s >= 0.0F &&
            std::isfinite(integral_limit) && integral_limit > 0.0F &&
            std::isfinite(hover_thrust) &&
            std::isfinite(thrust_min) && thrust_min >= 0.0F &&
            std::isfinite(thrust_max) && thrust_max <= 1.0F &&
            thrust_max > thrust_min &&
            std::isfinite(horizontal_thrust_margin) &&
            horizontal_thrust_margin >= 0.0F && effective_max > thrust_min &&
            hover_thrust >= thrust_min && hover_thrust <= effective_max &&
            std::isfinite(max_tilt_rad) && max_tilt_rad >= 0.0F &&
            max_tilt_rad < half_pi - 0.01F &&
            std::isfinite(maximum_dt_s) && maximum_dt_s > 0.0F &&
            maximum_dt_s <= 0.2F && maximum_position_age_us > 0U;
    }
};

/** @brief Vertical position/velocity loop; HAGL is deliberately not substituted for local z. */
class PositionControl final {
public:
    explicit PositionControl(const Config& config = {}) noexcept
        : config_(config), valid_config_(config_.valid())
    {
    }

    [[nodiscard]] bool valid_config() const noexcept { return valid_config_; }

    [[nodiscard]] bool update(
        const msg::VehicleLocalPosition& position,
        const float z_setpoint_m,
        const float vz_setpoint_user_m_s,
        const float tilt_x_rad,
        const float tilt_y_rad,
        const float yaw_rad,
        const float dt_s,
        const std::uint64_t now_us,
        msg::VehicleThrustSetpoint& thrust_output,
        msg::VehicleAttitudeSetpoint& attitude_output,
        const float takeoff_ramp = 1.0F,
        const bool allocator_thrust_saturated = false,
        const float yaw_rate_rad_s = msg::kInvalidFloat) noexcept
    {
        thrust_output = msg::VehicleThrustSetpoint{};
        attitude_output = msg::VehicleAttitudeSetpoint{};
        if (!valid_config_ || !std::isfinite(dt_s) || dt_s <= 0.0F ||
            dt_s > config_.maximum_dt_s ||
            !std::isfinite(tilt_x_rad) || !std::isfinite(tilt_y_rad) ||
            !std::isfinite(yaw_rad) ||
            (!std::isfinite(yaw_rate_rad_s) && !std::isnan(yaw_rate_rad_s)) ||
            !std::isfinite(takeoff_ramp) || takeoff_ramp < 0.0F ||
            takeoff_ramp > 1.0F || !position_fresh(position, now_us) ||
            !position.vz_valid || !std::isfinite(position.vz_m_s)) {
            reset();
            return false;
        }

        const bool has_z_target = std::isfinite(z_setpoint_m);
        if (!has_z_target && !std::isnan(z_setpoint_m)) {
            reset();
            return false;
        }
        if (!std::isfinite(vz_setpoint_user_m_s) &&
            !std::isnan(vz_setpoint_user_m_s)) {
            reset();
            return false;
        }

        float vz_setpoint = 0.0F;
        if (has_z_target && position.z_valid && std::isfinite(position.z_m)) {
            vz_setpoint = config_.kp_z * (z_setpoint_m - position.z_m);
        } else if (std::isfinite(vz_setpoint_user_m_s)) {
            vz_setpoint = vz_setpoint_user_m_s;
        } else {
            reset();
            return false;
        }
        vz_setpoint = std::clamp(
            vz_setpoint, -config_.max_up_speed, config_.max_down_speed);

        const float requested_tilt = std::hypot(tilt_x_rad, tilt_y_rad);
        if (!std::isfinite(requested_tilt)) {
            reset();
            return false;
        }
        float roll = tilt_x_rad;
        float pitch = tilt_y_rad;
        if (requested_tilt > config_.max_tilt_rad && requested_tilt > 0.0F) {
            const float scale = config_.max_tilt_rad / requested_tilt;
            roll *= scale;
            pitch *= scale;
        }

        math::Quatf tilt_yaw = math::Quatf::from_euler(roll, pitch, yaw_rad);
        if (!tilt_yaw.is_finite() || !tilt_yaw.normalize()) {
            reset();
            return false;
        }
        const math::Vector3f upward_direction =
            tilt_yaw.rotate({0.0F, 0.0F, -1.0F});
        const float vertical_projection = -upward_direction.z;
        if (!upward_direction.is_finite() ||
            !std::isfinite(vertical_projection) || vertical_projection <= 0.0F) {
            reset();
            return false;
        }

        const double error = static_cast<double>(vz_setpoint) -
                             static_cast<double>(position.vz_m_s);
        const double dt = static_cast<double>(dt_s);
        double filtered_derivative =
            static_cast<double>(filtered_vz_derivative_m_s2_);
        if (have_previous_velocity_) {
            const double raw_derivative =
                (static_cast<double>(position.vz_m_s) -
                 static_cast<double>(previous_vz_m_s_)) / dt;
            const double tau = static_cast<double>(config_.derivative_filter_tau_s);
            const double alpha = tau <= 0.0 ? 1.0 : dt / (tau + dt);
            filtered_derivative += alpha * (raw_derivative - filtered_derivative);
        }
        if (!std::isfinite(filtered_derivative) ||
            std::fabs(filtered_derivative) >
                static_cast<double>(std::numeric_limits<float>::max())) {
            reset();
            return false;
        }

        const double candidate_integral = std::clamp(
            static_cast<double>(integral_) +
                static_cast<double>(config_.ki_vz) * error * dt,
            -static_cast<double>(config_.integral_limit),
            static_cast<double>(config_.integral_limit));
        const double vertical_candidate =
            static_cast<double>(config_.hover_thrust) -
            static_cast<double>(config_.kp_vz) * error -
            candidate_integral +
            static_cast<double>(config_.kd_vz) * filtered_derivative;
        const double max_total = static_cast<double>(
            config_.thrust_max - config_.horizontal_thrust_margin);
        const double total_candidate =
            vertical_candidate / static_cast<double>(vertical_projection);
        const bool drives_upper = total_candidate > max_total && error < 0.0;
        const bool drives_lower =
            total_candidate < static_cast<double>(config_.thrust_min) && error > 0.0;
        const bool accept_integral =
            !allocator_thrust_saturated && takeoff_ramp >= 1.0F &&
            !drives_upper && !drives_lower;
        const double accepted_integral =
            accept_integral ? candidate_integral : static_cast<double>(integral_);

        const double vertical_raw =
            static_cast<double>(config_.hover_thrust) -
            static_cast<double>(config_.kp_vz) * error -
            accepted_integral +
            static_cast<double>(config_.kd_vz) * filtered_derivative;
        const double total_raw =
            vertical_raw / static_cast<double>(vertical_projection);
        if (!std::isfinite(total_raw)) {
            reset();
            return false;
        }
        const double bounded_total = std::clamp(
            total_raw, static_cast<double>(config_.thrust_min), max_total);
        const double ramped_total =
            bounded_total * static_cast<double>(takeoff_ramp);
        if (!std::isfinite(ramped_total) ||
            ramped_total > static_cast<double>(std::numeric_limits<float>::max())) {
            reset();
            return false;
        }

        // Maintain a valid attitude during zero-thrust spoolup; the non-zero
        // reference vector defines direction only. Restore actual collective.
        const float reference_magnitude =
            std::max(static_cast<float>(ramped_total), 1.0e-3F);
        const math::Vector3f thrust_ned =
            upward_direction * (-reference_magnitude);
        if (!ControlMath::thrustToAttitude(
                thrust_ned, yaw_rad, config_.max_tilt_rad,
                now_us, position.timestamp_sample, yaw_rate_rad_s,
                thrust_output, attitude_output)) {
            reset();
            thrust_output = msg::VehicleThrustSetpoint{};
            attitude_output = msg::VehicleAttitudeSetpoint{};
            return false;
        }
        thrust_output.xyz[2U] = -static_cast<float>(ramped_total);

        integral_ = static_cast<float>(accepted_integral);
        filtered_vz_derivative_m_s2_ = static_cast<float>(filtered_derivative);
        previous_vz_m_s_ = position.vz_m_s;
        last_vz_setpoint_m_s_ = vz_setpoint;
        have_previous_velocity_ = true;
        return true;
    }

    void reset() noexcept
    {
        integral_ = 0.0F;
        filtered_vz_derivative_m_s2_ = 0.0F;
        previous_vz_m_s_ = 0.0F;
        last_vz_setpoint_m_s_ = 0.0F;
        have_previous_velocity_ = false;
    }
    [[nodiscard]] float integral() const noexcept { return integral_; }
    [[nodiscard]] float last_vz_setpoint() const noexcept { return last_vz_setpoint_m_s_; }

private:
    [[nodiscard]] bool position_fresh(
        const msg::VehicleLocalPosition& p, const std::uint64_t now) const noexcept
    {
        return p.valid && now >= p.timestamp_sample &&
            now - p.timestamp_sample <= config_.maximum_position_age_us &&
            (p.timestamp == 0U || now >= p.timestamp);
    }

    Config config_{};
    float integral_{0.0F};
    float filtered_vz_derivative_m_s2_{0.0F};
    float previous_vz_m_s_{0.0F};
    float last_vz_setpoint_m_s_{0.0F};
    bool valid_config_{false};
    bool have_previous_velocity_{false};
};

} // namespace shahbaz::modules::mc_pos_control
