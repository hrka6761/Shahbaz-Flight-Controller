/**
 * @file SlewRate.hpp
 * @brief Bounded-rate scalar and wrapped-yaw setpoint changes.
 */

#pragma once

#include <cmath>

#include "shahbaz/math/math.hpp"

namespace shahbaz::math {

/** @brief Limits target movement to max_rate_per_s * dt_s. */
template <typename T>
class SlewRate final {
public:
    constexpr SlewRate(const T max_rate_per_s, const T initial = T{}) noexcept
        : max_rate_per_s_(max_rate_per_s), state_(initial)
    {
    }

    [[nodiscard]] T update(const T target, const float dt_s) noexcept
    {
        if (!std::isfinite(static_cast<float>(target)) || !std::isfinite(static_cast<float>(dt_s)) ||
            !std::isfinite(static_cast<float>(max_rate_per_s_)) || dt_s <= 0.0F || max_rate_per_s_ < T{}) {
            return state_;
        }
        const T max_step = max_rate_per_s_ * static_cast<T>(dt_s);
        const T delta = target - state_;
        if (delta > max_step) {
            state_ += max_step;
        } else if (delta < -max_step) {
            state_ -= max_step;
        } else {
            state_ = target;
        }
        return state_;
    }

    void reset(const T value) noexcept { state_ = value; }
    [[nodiscard]] T state() const noexcept { return state_; }

private:
    T max_rate_per_s_;
    T state_;
};

/** @brief Slew limiter for yaw that always takes the shortest wrapped angular path. */
class SlewRateYaw final {
public:
    constexpr SlewRateYaw(const float max_rate_rad_s, const float initial_rad = 0.0F) noexcept
        : max_rate_rad_s_(max_rate_rad_s), state_rad_(initial_rad)
    {
    }

    [[nodiscard]] float update(const float target_rad, const float dt_s) noexcept
    {
        if (!std::isfinite(target_rad) || !std::isfinite(dt_s) || !std::isfinite(max_rate_rad_s_) ||
            dt_s <= 0.0F || max_rate_rad_s_ < 0.0F) {
            return state_rad_;
        }
        const float delta = wrap_pi(target_rad - state_rad_);
        const float step = max_rate_rad_s_ * dt_s;
        state_rad_ = wrap_pi(state_rad_ + constrain(delta, -step, step));
        return state_rad_;
    }

    void reset(const float angle_rad) noexcept { state_rad_ = wrap_pi(angle_rad); }
    [[nodiscard]] float state() const noexcept { return state_rad_; }

private:
    float max_rate_rad_s_;
    float state_rad_;
};

} // namespace shahbaz::math
