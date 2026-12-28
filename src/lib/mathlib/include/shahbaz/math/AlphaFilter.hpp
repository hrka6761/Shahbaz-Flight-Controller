/**
 * @file AlphaFilter.hpp
 * @brief Discrete first-order low-pass filter with safe timing/input guards.
 */

#pragma once

#include <cmath>

#include "shahbaz/math/Vector.hpp"

namespace shahbaz::math {
namespace detail {

[[nodiscard]] inline bool finite_value(const float value) noexcept { return std::isfinite(value); }
[[nodiscard]] inline bool finite_value(const Vector2f& value) noexcept { return value.is_finite(); }
[[nodiscard]] inline bool finite_value(const Vector3f& value) noexcept { return value.is_finite(); }

} // namespace detail

/** @brief Exponential low-pass filter using alpha=dt/(tau+dt), with SI seconds for tau and dt. */
template <typename T>
class AlphaFilter final {
public:
    explicit constexpr AlphaFilter(const float tau_s = 0.1F) noexcept : tau_s_(tau_s) {}

    void set_tau(const float tau_s) noexcept
    {
        if (std::isfinite(tau_s) && tau_s >= 0.0F) {
            tau_s_ = tau_s;
        }
    }

    [[nodiscard]] T update(const T& sample, const float dt_s) noexcept
    {
        return update(sample, dt_s, tau_s_);
    }

    [[nodiscard]] T update(const T& sample, const float dt_s, const float tau_s) noexcept
    {
        if (!detail::finite_value(sample) || !std::isfinite(dt_s) || dt_s <= 0.0F ||
            !std::isfinite(tau_s) || tau_s < 0.0F) {
            return initialized_ ? state_ : T{};
        }
        if (!initialized_ || tau_s == 0.0F) {
            state_ = sample;
            initialized_ = true;
            return state_;
        }
        // Divide before adding so finite dt/tau values cannot overflow their sum.
        const float alpha = 1.0F / (1.0F + (tau_s / dt_s));
        state_ = state_ + (sample - state_) * alpha;
        return state_;
    }

    void reset() noexcept
    {
        state_ = T{};
        initialized_ = false;
    }
    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] const T& state() const noexcept { return state_; }

private:
    T state_{};
    float tau_s_{0.1F};
    bool initialized_{false};
};

} // namespace shahbaz::math
