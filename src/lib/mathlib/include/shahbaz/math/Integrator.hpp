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

/**
 * @brief Integrates angular rate and applies accumulated two-sample coning compensation.
 *
 * The returned value is the current trapezoidal delta plus this sample's
 * coning-correction increment. Summing returned values over a batch is
 * equivalent to accumulating the raw deltas and the PX4-style coning term.
 */
class IntegratorConing final {
public:
    /**
     * @brief Integrates one angular-rate sample and returns its corrected delta.
     *
     * The first valid sample uses the same rectangular convention as Integrator.
     * Later samples use trapezoidal integration. The coning correction is
     * 0.5 * (accumulated_delta + previous_delta / 6) cross current_delta.
     * Invalid input or an overflowing intermediate returns zero without
     * changing the accumulated state.
     */
    [[nodiscard]] Vector3f put(const Vector3f& angular_rate_rad_s, const float dt_s) noexcept
    {
        if (!angular_rate_rad_s.is_finite() || !std::isfinite(dt_s) || dt_s <= 0.0F) {
            return {};
        }

        const Vector3f delta = initialized_
                                   ? (previous_rate_ + angular_rate_rad_s) * (0.5F * dt_s)
                                   : angular_rate_rad_s * dt_s;
        if (!delta.is_finite()) {
            return {};
        }

        const Vector3f correction_basis = accumulated_delta_ + previous_delta_ * (1.0F / 6.0F);
        if (!correction_basis.is_finite()) {
            return {};
        }

        const Vector3f correction = correction_basis.cross(delta) * 0.5F;
        const Vector3f corrected_delta = delta + correction;
        const Vector3f next_accumulated_delta = accumulated_delta_ + delta;
        if (!correction.is_finite() || !corrected_delta.is_finite() ||
            !next_accumulated_delta.is_finite()) {
            return {};
        }

        previous_rate_ = angular_rate_rad_s;
        previous_delta_ = delta;
        accumulated_delta_ = next_accumulated_delta;
        initialized_ = true;
        return corrected_delta;
    }

    /** @brief Clears all integration and coning history. */
    void reset() noexcept
    {
        previous_rate_ = {};
        previous_delta_ = {};
        accumulated_delta_ = {};
        initialized_ = false;
    }

private:
    Vector3f previous_rate_{};
    Vector3f previous_delta_{};
    Vector3f accumulated_delta_{};
    bool initialized_{false};
};

} // namespace shahbaz::math
