/**
 * @file Integrator.hpp
 * @brief Trapezoidal vector integration and a two-sample coning correction.
 */

#pragma once

#include <cmath>

#include "shahbaz/math/Vector.hpp"

namespace shahbaz::math {

/** @brief Integrates a vector rate in SI units to a delta over each call. */
class Integrator final {
public:
    /** @brief Returns trapezoidal delta; invalid samples and nonpositive dt yield zero and do not alter state. */
    [[nodiscard]] Vector3f put(const Vector3f& rate, const float dt_s) noexcept
    {
        if (!rate.is_finite() || !std::isfinite(dt_s) || dt_s <= 0.0F) {
            return {};
        }
        const Vector3f delta = initialized_ ? (previous_rate_ + rate) * (0.5F * dt_s) : rate * dt_s;
        if (!delta.is_finite()) {
            return {};
        }
        previous_rate_ = rate;
        initialized_ = true;
        return delta;
    }

    void reset() noexcept
    {
        previous_rate_ = {};
        initialized_ = false;
    }

private:
    Vector3f previous_rate_{};
    bool initialized_{false};
};

/** @brief Integrates angular rate and adds delta-theta coning compensation per sample pair. */
class IntegratorConing final {
public:
    /** @brief Uses the first-order two-sample correction previous_delta x current_delta / 12. */
    [[nodiscard]] Vector3f put(const Vector3f& angular_rate_rad_s, const float dt_s) noexcept
    {
        const Vector3f delta = integrator_.put(angular_rate_rad_s, dt_s);
        if (!angular_rate_rad_s.is_finite() || !std::isfinite(dt_s) || dt_s <= 0.0F) {
            return {};
        }
        const Vector3f corrected = has_previous_delta_ ? delta + previous_delta_.cross(delta) * (1.0F / 12.0F) : delta;
        if (!corrected.is_finite()) {
            return {};
        }
        previous_delta_ = delta;
        has_previous_delta_ = true;
        return corrected;
    }

    void reset() noexcept
    {
        integrator_.reset();
        previous_delta_ = {};
        has_previous_delta_ = false;
    }

private:
    Integrator integrator_{};
    Vector3f previous_delta_{};
    bool has_previous_delta_{false};
};

} // namespace shahbaz::math
