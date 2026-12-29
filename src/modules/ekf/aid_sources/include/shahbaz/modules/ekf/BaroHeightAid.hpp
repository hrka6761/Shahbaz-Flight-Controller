/**
 * @file BaroHeightAid.hpp
 * @brief Barometric altitude validation, thermal bias learning and ground-effect deadzone.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "messages.hpp"

namespace shahbaz::modules::ekf {

struct HeightBiasConfig final {
    float learning_alpha{0.02F};
    float max_abs_bias_m{5.0F};
    float max_temperature_slope_m_per_c{0.05F};
    float temperature_reference_min_delta_c{0.5F};

    [[nodiscard]] bool valid() const noexcept
    {
        return std::isfinite(learning_alpha) && learning_alpha > 0.0F &&
               learning_alpha <= 1.0F && std::isfinite(max_abs_bias_m) &&
               max_abs_bias_m > 0.0F &&
               std::isfinite(max_temperature_slope_m_per_c) &&
               max_temperature_slope_m_per_c >= 0.0F &&
               std::isfinite(temperature_reference_min_delta_c) &&
               temperature_reference_min_delta_c > 0.0F;
    }
};

class HeightBiasEstimator final {
public:
    explicit HeightBiasEstimator(HeightBiasConfig config = {}) noexcept
        : config_(config)
    {
    }

    [[nodiscard]] float bias_m() const noexcept { return bias_m_; }
    [[nodiscard]] float temperature_slope_m_per_c() const noexcept
    {
        return temperature_slope_m_per_c_;
    }
    [[nodiscard]] float reference_temperature_c() const noexcept
    {
        return reference_temperature_c_;
    }

    [[nodiscard]] bool valid_config() const noexcept
    {
        return config_.valid();
    }

    [[nodiscard]] float correction_m(const float temperature_c) const noexcept
    {
        if (!std::isfinite(temperature_c) || !have_reference_temperature_) {
            return bias_m_;
        }
        return bias_m_ +
            temperature_slope_m_per_c_ * (temperature_c - reference_temperature_c_);
    }

    /**
     * @brief Learn pressure/thermal bias only with explicit ground + stationary evidence.
     *
     * The caller supplies prediction in NED-down coordinates and raw barometric
     * down position. Large residuals never train the estimator.
     */
    [[nodiscard]] bool update(
        const float raw_z_down_m,
        const float predicted_z_down_m,
        const float temperature_c,
        const bool ground_contact,
        const bool stationary,
        const float learning_gate_m = 1.0F) noexcept
    {
        if (!valid_config() || !ground_contact || !stationary ||
            !std::isfinite(raw_z_down_m) || !std::isfinite(predicted_z_down_m) ||
            !std::isfinite(temperature_c) || !std::isfinite(learning_gate_m) ||
            learning_gate_m <= 0.0F) {
            return false;
        }

        const float residual = predicted_z_down_m - raw_z_down_m - correction_m(temperature_c);
        if (!std::isfinite(residual) || std::fabs(residual) > learning_gate_m) {
            return false;
        }

        if (!have_reference_temperature_) {
            reference_temperature_c_ = temperature_c;
            have_reference_temperature_ = true;
        } else {
            const float temperature_delta = temperature_c - last_temperature_c_;
            if (have_previous_residual_ &&
                std::fabs(temperature_delta) >= config_.temperature_reference_min_delta_c) {
                const float candidate_slope =
                    (residual - last_residual_m_) / temperature_delta;
                if (std::isfinite(candidate_slope)) {
                    const float limited_slope = std::clamp(
                        candidate_slope,
                        -config_.max_temperature_slope_m_per_c,
                        config_.max_temperature_slope_m_per_c);
                    temperature_slope_m_per_c_ += config_.learning_alpha *
                        (limited_slope - temperature_slope_m_per_c_);
                }
            }
        }

        bias_m_ = std::clamp(
            bias_m_ + config_.learning_alpha * residual,
            -config_.max_abs_bias_m,
            config_.max_abs_bias_m);
        last_temperature_c_ = temperature_c;
        last_residual_m_ = residual;
        have_previous_residual_ = true;
        return true;
    }

    void reset() noexcept
    {
        bias_m_ = 0.0F;
        temperature_slope_m_per_c_ = 0.0F;
        reference_temperature_c_ = 0.0F;
        last_temperature_c_ = 0.0F;
        last_residual_m_ = 0.0F;
        have_reference_temperature_ = false;
        have_previous_residual_ = false;
    }

private:
    HeightBiasConfig config_{};
    float bias_m_{0.0F};
    float temperature_slope_m_per_c_{0.0F};
    float reference_temperature_c_{0.0F};
    float last_temperature_c_{0.0F};
    float last_residual_m_{0.0F};
    bool have_reference_temperature_{false};
    bool have_previous_residual_{false};
};

struct BaroHeightAidConfig final {
    std::uint64_t max_age_us{250000U};
    float measurement_variance_m2{0.25F};
    float minimum_innovation_gate_m{3.0F};
    float innovation_sigma_gate{3.0F};
    float ground_effect_hagl_m{0.5F};
    float ground_effect_deadzone_m{0.2F};
    float ground_effect_variance_scale{4.0F};
    HeightBiasConfig bias{};

    [[nodiscard]] bool valid() const noexcept
    {
        return max_age_us > 0U &&
               std::isfinite(measurement_variance_m2) && measurement_variance_m2 > 0.0F &&
               std::isfinite(minimum_innovation_gate_m) && minimum_innovation_gate_m > 0.0F &&
               std::isfinite(innovation_sigma_gate) && innovation_sigma_gate > 0.0F &&
               std::isfinite(ground_effect_hagl_m) && ground_effect_hagl_m >= 0.0F &&
               std::isfinite(ground_effect_deadzone_m) && ground_effect_deadzone_m >= 0.0F &&
               std::isfinite(ground_effect_variance_scale) &&
               ground_effect_variance_scale >= 1.0F && bias.valid();
    }
};

struct BaroHeightResult final {
    std::uint64_t timestamp_sample_us{0U};
    float z_down_m{msg::kInvalidFloat};
    float variance_m2{msg::kInvalidFloat};
    float innovation_m{msg::kInvalidFloat};
    bool valid{false};
    bool ground_effect_deadzone{false};
    bool innovation_rejected{false};
};

/**
 * @brief Validates and converts VehicleAirData altitude (positive up) to NED z (positive down).
 *
 * Pressure/temperature validity is checked independently of ToF. A barometer
 * measurement is never held valid after max_age_us. Ground-effect deadzone
 * attenuates small innovations close to the surface without modifying HAGL.
 */
class BaroHeightAid final {
public:
    explicit BaroHeightAid(BaroHeightAidConfig config = {}) noexcept
        : config_(config), bias_(config.bias)
    {
    }

    [[nodiscard]] bool valid_config() const noexcept { return config_.valid(); }
    [[nodiscard]] const HeightBiasEstimator& bias_estimator() const noexcept
    {
        return bias_;
    }
    [[nodiscard]] HeightBiasEstimator& bias_estimator() noexcept { return bias_; }

    void reset() noexcept
    {
        bias_.reset();
        last_bias_sample_time_us_ = 0U;
        have_bias_sample_time_ = false;
    }

    [[nodiscard]] BaroHeightResult evaluate(
        const msg::VehicleAirData& sample,
        const std::uint64_t now_us,
        const float predicted_z_down_at_sample_m,
        const float predicted_variance_m2,
        const float hagl_m,
        const bool hagl_valid,
        const bool ground_contact,
        const bool stationary) noexcept
    {
        BaroHeightResult result{};
        result.timestamp_sample_us = sample.timestamp_sample;
        if (!config_.valid() || !sample.valid || now_us < sample.timestamp_sample ||
            now_us - sample.timestamp_sample >= config_.max_age_us ||
            !std::isfinite(sample.baro_alt_rel_m) ||
            !std::isfinite(sample.pressure_pa) ||
            sample.pressure_pa < 1000.0F || sample.pressure_pa > 120000.0F ||
            !std::isfinite(sample.temperature_c) ||
            sample.temperature_c < -40.0F || sample.temperature_c > 85.0F ||
            !std::isfinite(predicted_z_down_at_sample_m) ||
            !std::isfinite(predicted_variance_m2) || predicted_variance_m2 < 0.0F) {
            return result;
        }

        const float raw_z_down = -sample.baro_alt_rel_m;
        // A WorkQueue may be woken by several independent topics for one sensor
        // sample. Learn a thermal/pressure correction at most once per timestamp.
        if (!have_bias_sample_time_ ||
            sample.timestamp_sample > last_bias_sample_time_us_) {
            (void)bias_.update(
                raw_z_down,
                predicted_z_down_at_sample_m,
                sample.temperature_c,
                ground_contact,
                stationary);
            last_bias_sample_time_us_ = sample.timestamp_sample;
            have_bias_sample_time_ = true;
        }

        float corrected_z_down = raw_z_down + bias_.correction_m(sample.temperature_c);
        float variance = config_.measurement_variance_m2;
        if (hagl_valid && std::isfinite(hagl_m) &&
            hagl_m >= 0.0F && hagl_m <= config_.ground_effect_hagl_m) {
            const float innovation =
                corrected_z_down - predicted_z_down_at_sample_m;
            if (std::fabs(innovation) <= config_.ground_effect_deadzone_m) {
                corrected_z_down = predicted_z_down_at_sample_m;
                result.ground_effect_deadzone = true;
            } else {
                corrected_z_down -=
                    std::copysign(config_.ground_effect_deadzone_m, innovation);
            }
            variance *= config_.ground_effect_variance_scale;
        }

        const float innovation = corrected_z_down - predicted_z_down_at_sample_m;
        const float gate = std::max(
            config_.minimum_innovation_gate_m,
            config_.innovation_sigma_gate *
                std::sqrt(variance + predicted_variance_m2));
        if (!std::isfinite(innovation) || std::fabs(innovation) > gate) {
            result.innovation_m = innovation;
            result.innovation_rejected = true;
            return result;
        }

        result.z_down_m = corrected_z_down;
        result.variance_m2 = variance;
        result.innovation_m = innovation;
        result.valid = true;
        return result;
    }

private:
    BaroHeightAidConfig config_{};
    HeightBiasEstimator bias_{};
    std::uint64_t last_bias_sample_time_us_{0U};
    bool have_bias_sample_time_{false};
};

} // namespace shahbaz::modules::ekf
