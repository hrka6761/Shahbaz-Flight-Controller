/**
 * @file BiquadFilter.hpp
 * @brief Second-order notch filter using normalized RBJ coefficients.
 */

#pragma once

#include <cmath>

namespace shahbaz::math {

/** @brief Direct-form-I biquad configured as a notch; all frequencies are in hertz. */
class BiquadFilter final {
public:
    /** @brief Configures notch frequency and Q; invalid or Nyquist-exceeding values are rejected. */
    [[nodiscard]] bool configure_notch(
        const float sample_rate_hz,
        const float center_frequency_hz,
        const float quality_factor) noexcept
    {
        if (!std::isfinite(sample_rate_hz) || !std::isfinite(center_frequency_hz) ||
            !std::isfinite(quality_factor) || sample_rate_hz <= 0.0F || center_frequency_hz <= 0.0F ||
            center_frequency_hz >= 0.5F * sample_rate_hz || quality_factor <= 0.0F) {
            return false;
        }
        const float omega = 2.0F * 3.14159265358979323846F * center_frequency_hz / sample_rate_hz;
        const float cosine = std::cos(omega);
        const float alpha = std::sin(omega) / (2.0F * quality_factor);
        const float inverse_a0 = 1.0F / (1.0F + alpha);
        b0_ = inverse_a0;
        b1_ = -2.0F * cosine * inverse_a0;
        b2_ = inverse_a0;
        a1_ = -2.0F * cosine * inverse_a0;
        a2_ = (1.0F - alpha) * inverse_a0;
        reset();
        configured_ = true;
        return true;
    }

    /** @brief Filters one sample; non-finite input is ignored and the last output is retained. */
    [[nodiscard]] float update(const float input) noexcept
    {
        if (!configured_ || !std::isfinite(input)) {
            return y1_;
        }
        const float output = b0_ * input + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
        if (!std::isfinite(output)) {
            return y1_;
        }
        x2_ = x1_;
        x1_ = input;
        y2_ = y1_;
        y1_ = output;
        return output;
    }

    void reset() noexcept
    {
        x1_ = 0.0F;
        x2_ = 0.0F;
        y1_ = 0.0F;
        y2_ = 0.0F;
    }

    [[nodiscard]] bool configured() const noexcept { return configured_; }

private:
    float b0_{1.0F};
    float b1_{0.0F};
    float b2_{0.0F};
    float a1_{0.0F};
    float a2_{0.0F};
    float x1_{0.0F};
    float x2_{0.0F};
    float y1_{0.0F};
    float y2_{0.0F};
    bool configured_{false};
};

using NotchFilter = BiquadFilter;

} // namespace shahbaz::math
