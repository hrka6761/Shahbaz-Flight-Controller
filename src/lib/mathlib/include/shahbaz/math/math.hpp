/**
 * @file math.hpp
 * @brief Scalar helpers with explicit finite-input and angle-boundary behavior.
 */

#pragma once

#include <algorithm>
#include <cmath>

#include "shahbaz/math/Vector.hpp"

namespace shahbaz::math {

inline constexpr float kPi = 3.14159265358979323846F;
inline constexpr float kTwoPi = 2.0F * kPi;

template <typename T>
[[nodiscard]] constexpr T constrain(const T value, const T minimum, const T maximum) noexcept
{
    return value < minimum ? minimum : (value > maximum ? maximum : value);
}

/** @brief Wraps finite radians into [-pi, pi); non-finite input is returned unchanged. */
[[nodiscard]] inline float wrap_pi(const float angle_rad) noexcept
{
    if (!std::isfinite(angle_rad)) {
        return angle_rad;
    }
    float wrapped = std::fmod(angle_rad + kPi, kTwoPi);
    if (wrapped < 0.0F) {
        wrapped += kTwoPi;
    }
    return wrapped - kPi;
}

[[nodiscard]] inline bool isFinite(const float value) noexcept { return std::isfinite(value); }
[[nodiscard]] inline bool isFinite(const Vector2f& value) noexcept { return value.is_finite(); }
[[nodiscard]] inline bool isFinite(const Vector3f& value) noexcept { return value.is_finite(); }

/** @brief Moves value toward target by no more than max_step; invalid inputs preserve value. */
[[nodiscard]] inline float gradual(const float value, const float target, const float max_step) noexcept
{
    if (!std::isfinite(value) || !std::isfinite(target) || !std::isfinite(max_step) || max_step < 0.0F) {
        return value;
    }
    return value + constrain(target - value, -max_step, max_step);
}

} // namespace shahbaz::math
