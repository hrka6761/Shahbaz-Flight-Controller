/**
 * @file PID.hpp
 * @brief Finite-safe scalar PID and three-axis rate control.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cmath>
#include <limits>

#include "shahbaz/math/Vector.hpp"

namespace shahbaz::pid {

class PID final {
public:
    struct Config final {
        float kp{0.0F};
        float ki{0.0F};
        float kd{0.0F};
        float derivative_tau_s{0.0F};
        float integral_min{-1.0F};
        float integral_max{1.0F};
        float output_min{-1.0F};
        float output_max{1.0F};
    };

    PID() noexcept = default;

    explicit PID(const Config& config) noexcept
    {
        (void)configure(config);
    }

    /**
     * @brief Validate and install a configuration.
     * @return false without changing the current configuration/state on invalid input.
     */
    [[nodiscard]] bool configure(const Config& config) noexcept
    {
        if (!validConfig(config)) {
            return false;
        }
        config_ = config;
        reset();
        return true;
    }

    void reset() noexcept
    {
        integral_ = 0.0F;
        filtered_derivative_ = 0.0F;
        previous_measurement_ = 0.0F;
        initialized_ = false;
        output_ = std::clamp(0.0F, config_.output_min, config_.output_max);
    }

    [[nodiscard]] float update(float setpoint, float measurement, float dt_s) noexcept
    {
        if (!std::isfinite(setpoint) || !std::isfinite(measurement) ||
            !std::isfinite(dt_s) || dt_s <= 0.0F) {
            return output_;
        }

        // Use double for intermediate arithmetic so finite float inputs cannot overflow
        // during subtraction, gain multiplication, or integration.
        const double dt = static_cast<double>(dt_s);
        const double error = static_cast<double>(setpoint) -
                             static_cast<double>(measurement);

        double next_filtered_derivative = static_cast<double>(filtered_derivative_);
        if (initialized_) {
            const double raw_derivative =
                (static_cast<double>(measurement) -
                 static_cast<double>(previous_measurement_)) / dt;
            const double tau = static_cast<double>(config_.derivative_tau_s);
            const double alpha = (tau <= 0.0) ? 1.0 : dt / (tau + dt);
            next_filtered_derivative +=
                alpha * (raw_derivative - next_filtered_derivative);
        }

        const double max_float =
            static_cast<double>(std::numeric_limits<float>::max());
        if (!std::isfinite(next_filtered_derivative) ||
            std::fabs(next_filtered_derivative) > max_float) {
            return output_;
        }

        const double candidate_integral = std::clamp(
            static_cast<double>(integral_) +
                static_cast<double>(config_.ki) * error * dt,
            static_cast<double>(config_.integral_min),
            static_cast<double>(config_.integral_max));

        const double output_min = static_cast<double>(config_.output_min);
        const double output_max = static_cast<double>(config_.output_max);
        const double derivative_term =
            static_cast<double>(config_.kd) * next_filtered_derivative;
        const double unconstrained_with_candidate =
            static_cast<double>(config_.kp) * error +
            candidate_integral - derivative_term;

        // Conditional integration: do not accumulate farther into an output limit,
        // but permit integration in the direction that brings the output back.
        const bool drives_high_saturation =
            unconstrained_with_candidate > output_max && error > 0.0;
        const bool drives_low_saturation =
            unconstrained_with_candidate < output_min && error < 0.0;
        const double accepted_integral =
            (drives_high_saturation || drives_low_saturation)
                ? static_cast<double>(integral_)
                : candidate_integral;

        const double bounded_output = std::clamp(
            static_cast<double>(config_.kp) * error +
                accepted_integral - derivative_term,
            output_min, output_max);

        // Commit all state only after the complete calculation is known to be safe.
        filtered_derivative_ = static_cast<float>(next_filtered_derivative);
        previous_measurement_ = measurement;
        initialized_ = true;
        integral_ = static_cast<float>(accepted_integral);
        output_ = static_cast<float>(bounded_output);
        return output_;
    }

    [[nodiscard]] float integral() const noexcept { return integral_; }
    [[nodiscard]] float output() const noexcept { return output_; }

private:
    [[nodiscard]] static bool validConfig(const Config& config) noexcept
    {
        return std::isfinite(config.kp) &&
               std::isfinite(config.ki) &&
               std::isfinite(config.kd) &&
               std::isfinite(config.derivative_tau_s) &&
               std::isfinite(config.integral_min) &&
               std::isfinite(config.integral_max) &&
               std::isfinite(config.output_min) &&
               std::isfinite(config.output_max) &&
               config.derivative_tau_s >= 0.0F &&
               config.integral_min <= config.integral_max &&
               config.output_min <= config.output_max;
    }

    Config config_{};
    float integral_{0.0F};
    float filtered_derivative_{0.0F};
    float previous_measurement_{0.0F};
    float output_{0.0F};
    bool initialized_{false};
};

struct RateConfig final {
    shahbaz::math::Vector3f kp{0.0F, 0.0F, 0.0F};
    shahbaz::math::Vector3f ki{0.0F, 0.0F, 0.0F};
    shahbaz::math::Vector3f kd{0.0F, 0.0F, 0.0F};
    shahbaz::math::Vector3f kff{0.0F, 0.0F, 0.0F};
    float max_rate_error{5.0F};
    float max_torque{1.0F};
};

struct Saturation final {
    std::array<bool, 3> positive{};
    std::array<bool, 3> negative{};
};

class RateControl final {
public:
    explicit RateControl(const RateConfig& config = {}) noexcept
    {
        (void)configure(config);
    }

    /**
     * @brief Validate and install rate-controller gains and limits.
     * @return false without changing the current configuration/state on invalid input.
     */
    [[nodiscard]] bool configure(const RateConfig& config) noexcept
    {
        if (!config.kp.is_finite() || !config.ki.is_finite() ||
            !config.kd.is_finite() || !config.kff.is_finite() ||
            !std::isfinite(config.max_rate_error) ||
            !std::isfinite(config.max_torque) ||
            config.max_rate_error <= 0.0F || config.max_torque <= 0.0F) {
            return false;
        }
        config_ = config;
        resetIntegral();
        return true;
    }

    void resetIntegral() noexcept
    {
        integral_ = {};
    }

    [[nodiscard]] shahbaz::math::Vector3f integral() const noexcept
    {
        return integral_;
    }

    [[nodiscard]] shahbaz::math::Vector3f update(
        shahbaz::math::Vector3f setpoint,
        shahbaz::math::Vector3f rate,
        shahbaz::math::Vector3f angular_acceleration,
        float dt_s,
        bool landed,
        const Saturation& saturation = {}) noexcept
    {
        if (!setpoint.is_finite() || !rate.is_finite() ||
            !angular_acceleration.is_finite() ||
            !std::isfinite(dt_s) || dt_s <= 0.0F) {
            return {};
        }

        const double sp[3]{setpoint.x, setpoint.y, setpoint.z};
        const double measured[3]{rate.x, rate.y, rate.z};
        const double acceleration[3]{
            angular_acceleration.x, angular_acceleration.y, angular_acceleration.z};
        const double kp[3]{config_.kp.x, config_.kp.y, config_.kp.z};
        const double ki[3]{config_.ki.x, config_.ki.y, config_.ki.z};
        const double kd[3]{config_.kd.x, config_.kd.y, config_.kd.z};
        const double kff[3]{config_.kff.x, config_.kff.y, config_.kff.z};
        const double old_integral[3]{integral_.x, integral_.y, integral_.z};
        double next_integral[3]{};
        double output[3]{};

        const double max_error = static_cast<double>(config_.max_rate_error);
        const double max_torque = static_cast<double>(config_.max_torque);
        const double dt = static_cast<double>(dt_s);

        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            const double error = sp[axis] - measured[axis];
            const double integration_factor =
                std::clamp(1.0 - std::fabs(error) / max_error, 0.0, 1.0);
            const double increment =
                ki[axis] * error * dt * integration_factor;

            double candidate_integral = landed
                ? 0.0
                : std::clamp(old_integral[axis] + increment,
                             -max_torque, max_torque);
            const double applied_increment =
                candidate_integral - old_integral[axis];

            // Respect allocator feedback only when integration drives farther into
            // the indicated directional limit.
            const bool allocator_blocks =
                (saturation.positive[axis] && applied_increment > 0.0) ||
                (saturation.negative[axis] && applied_increment < 0.0);
            if (!landed && allocator_blocks) {
                candidate_integral = old_integral[axis];
            }

            // Also apply local conditional integration at this controller's own
            // torque clamp, even when no allocator saturation flag is available.
            const double provisional_torque =
                kp[axis] * error + candidate_integral -
                kd[axis] * acceleration[axis] + kff[axis] * sp[axis];
            if (!landed &&
                ((provisional_torque > max_torque &&
                  candidate_integral > old_integral[axis]) ||
                 (provisional_torque < -max_torque &&
                  candidate_integral < old_integral[axis]))) {
                candidate_integral = old_integral[axis];
            }

            const double torque =
                kp[axis] * error + candidate_integral -
                kd[axis] * acceleration[axis] + kff[axis] * sp[axis];
            next_integral[axis] = candidate_integral;
            output[axis] = std::clamp(torque, -max_torque, max_torque);
        }

        // All arithmetic above uses double intermediates and validated finite
        // float configuration/input, so the final bounded results are representable.
        integral_ = {
            static_cast<float>(next_integral[0]),
            static_cast<float>(next_integral[1]),
            static_cast<float>(next_integral[2])
        };
        return {
            static_cast<float>(output[0]),
            static_cast<float>(output[1]),
            static_cast<float>(output[2])
        };
    }

private:
    RateConfig config_{};
    shahbaz::math::Vector3f integral_{};
};

} // namespace shahbaz::pid
