/**
 * @file RangefinderHeightAid.hpp
 * @brief Geometry-corrected ToF HAGL, explicit ground reference and consistency gate.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/math/Vector.hpp"

namespace shahbaz::modules::ekf {

struct RangefinderHeightAidConfig final {
    std::uint64_t max_sample_age_us{150000U};
    std::uint64_t max_attitude_age_us{12000U};
    std::uint64_t max_kinematic_gap_us{250000U};
    float minimum_signal_quality{25.0F}; // VL53L0X driver minimum valid quality.
    float minimum_beam_down_cosine{0.90F};
    float attitude_sigma_rad{0.03F};
    float base_range_sigma_m{0.01F};
    float minimum_variance_m2{1.0e-5F};
    float jump_base_gate_m{0.20F};
    float jump_rate_error_m_s{2.0F};
    std::array<float, 4U> sensor_to_body_q{{1.0F, 0.0F, 0.0F, 0.0F}};
    math::Vector3f beam_sensor_frd{0.0F, 0.0F, 1.0F};
    math::Vector3f sensor_offset_body_frd{};

    [[nodiscard]] bool valid() const noexcept
    {
        if (max_sample_age_us == 0U || max_attitude_age_us == 0U ||
            max_kinematic_gap_us == 0U ||
            !std::isfinite(minimum_signal_quality) ||
            minimum_signal_quality < 1.0F || minimum_signal_quality > 100.0F ||
            !std::isfinite(minimum_beam_down_cosine) ||
            minimum_beam_down_cosine <= 0.0F ||
            minimum_beam_down_cosine > 1.0F ||
            !std::isfinite(attitude_sigma_rad) || attitude_sigma_rad < 0.0F ||
            !std::isfinite(base_range_sigma_m) || base_range_sigma_m <= 0.0F ||
            !std::isfinite(minimum_variance_m2) || minimum_variance_m2 <= 0.0F ||
            !std::isfinite(jump_base_gate_m) || jump_base_gate_m <= 0.0F ||
            !std::isfinite(jump_rate_error_m_s) || jump_rate_error_m_s < 0.0F ||
            !beam_sensor_frd.is_finite() ||
            beam_sensor_frd.norm() < 1.0e-6F ||
            !sensor_offset_body_frd.is_finite()) {
            return false;
        }
        for (const float value : sensor_to_body_q) {
            if (!std::isfinite(value)) return false;
        }
        float q_norm = 0.0F;
        for (const float value : sensor_to_body_q) q_norm += value * value;
        return q_norm > 0.99F && q_norm < 1.01F;
    }
};

struct RangefinderHeightResult final {
    std::uint64_t timestamp_sample_us{0U};
    float hagl_m{msg::kInvalidFloat}; // Positive upward height above the measured surface.
    float hagl_variance_m2{msg::kInvalidFloat};
    float z_tof_rel_m{msg::kInvalidFloat}; // NED down, relative to explicit ground reference.
    float z_variance_m2{msg::kInvalidFloat};
    float vertical_beam_cosine{msg::kInvalidFloat};
    float range_weight{0.0F};
    std::uint8_t signal_quality{0U};
    bool hagl_valid{false};
    bool z_valid{false};
    bool rejected_kinematic_jump{false};
};

/**
 * @brief Uses the measured mounting quaternion, beam vector and body offset.
 *
 * HAGL remains independently valid without a takeoff reference. Relative NED
 * height is withheld until a valid ground-contact message captures the range
 * reference. Kinematic jumps do not move the accepted reference history.
 */
class RangefinderHeightAid final {
public:
    explicit RangefinderHeightAid(RangefinderHeightAidConfig config = {}) noexcept
        : config_(config)
    {
    }

    [[nodiscard]] bool valid_config() const noexcept { return config_.valid(); }
    [[nodiscard]] bool has_ground_reference() const noexcept { return has_ground_reference_; }
    [[nodiscard]] float ground_reference_hagl_m() const noexcept
    {
        return ground_reference_hagl_m_;
    }

    [[nodiscard]] static math::Vector3f rotate(
        const std::array<float, 4U>& quaternion,
        const math::Vector3f& vector) noexcept
    {
        const math::Vector3f qv{
            quaternion[1U], quaternion[2U], quaternion[3U]};
        const math::Vector3f twice_cross = 2.0F * qv.cross(vector);
        return vector + quaternion[0U] * twice_cross + qv.cross(twice_cross);
    }

    [[nodiscard]] static std::array<float, 4U> multiply(
        const std::array<float, 4U>& lhs,
        const std::array<float, 4U>& rhs) noexcept
    {
        return {
            lhs[0U] * rhs[0U] - lhs[1U] * rhs[1U] -
                lhs[2U] * rhs[2U] - lhs[3U] * rhs[3U],
            lhs[0U] * rhs[1U] + lhs[1U] * rhs[0U] +
                lhs[2U] * rhs[3U] - lhs[3U] * rhs[2U],
            lhs[0U] * rhs[2U] - lhs[1U] * rhs[3U] +
                lhs[2U] * rhs[0U] + lhs[3U] * rhs[1U],
            lhs[0U] * rhs[3U] + lhs[1U] * rhs[2U] -
                lhs[2U] * rhs[1U] + lhs[3U] * rhs[0U]
        };
    }

    [[nodiscard]] static bool normalize(std::array<float, 4U>& q) noexcept
    {
        float norm_squared = 0.0F;
        for (const float value : q) {
            if (!std::isfinite(value)) return false;
            norm_squared += value * value;
        }
        const float norm = std::sqrt(norm_squared);
        if (!std::isfinite(norm) || norm < 1.0e-6F) return false;
        for (float& value : q) value /= norm;
        return true;
    }

    [[nodiscard]] bool capture_ground_reference(
        const RangefinderHeightResult& current,
        const msg::VehicleLandDetected& land) noexcept
    {
        if (!current.hagl_valid || !std::isfinite(current.hagl_m) ||
            !land.valid || (!land.ground_contact && !land.landed)) {
            return false;
        }
        ground_reference_hagl_m_ = current.hagl_m;
        has_ground_reference_ = true;
        have_previous_z_ = true;
        previous_z_tof_m_ = 0.0F;
        previous_sample_time_us_ = current.timestamp_sample_us;
        previous_variance_m2_ = current.hagl_variance_m2;
        return true;
    }

    [[nodiscard]] RangefinderHeightResult evaluate(
        const msg::DistanceSensor& range,
        const msg::VehicleAttitude& attitude,
        const std::uint64_t now_us,
        const float predicted_vz_down_m_s) noexcept
    {
        RangefinderHeightResult output{};
        output.timestamp_sample_us = range.timestamp_sample;
        output.signal_quality = range.signal_quality;
        if (!config_.valid() || !range.valid || !attitude.valid ||
            range.range_status != 0U ||
            range.signal_quality < config_.minimum_signal_quality ||
            range.signal_quality > 100U ||
            !std::isfinite(range.current_distance_m) ||
            !std::isfinite(range.min_distance_m) ||
            !std::isfinite(range.max_distance_m) ||
            range.min_distance_m < 0.0F ||
            range.max_distance_m <= range.min_distance_m ||
            range.current_distance_m < range.min_distance_m ||
            range.current_distance_m > range.max_distance_m ||
            !std::isfinite(predicted_vz_down_m_s) ||
            now_us < range.timestamp_sample ||
            now_us - range.timestamp_sample >= config_.max_sample_age_us ||
            attitude.timestamp_sample > range.timestamp_sample ||
            range.timestamp_sample - attitude.timestamp_sample >
                config_.max_attitude_age_us) {
            return output;
        }

        std::array<float, 4U> vehicle_q{
            attitude.q[0U], attitude.q[1U], attitude.q[2U], attitude.q[3U]};
        if (!normalize(vehicle_q)) return output;
        std::array<float, 4U> sensor_to_body = config_.sensor_to_body_q;
        if (!normalize(sensor_to_body)) return output;

        const math::Vector3f beam_sensor =
            config_.beam_sensor_frd / config_.beam_sensor_frd.norm();
        const math::Vector3f beam_body = rotate(sensor_to_body, beam_sensor);
        const math::Vector3f beam_ned = rotate(vehicle_q, beam_body);
        const math::Vector3f offset_body =
            rotate(sensor_to_body, config_.sensor_offset_body_frd);
        const math::Vector3f offset_ned = rotate(vehicle_q, offset_body);
        if (!beam_ned.is_finite() || !offset_ned.is_finite() ||
            beam_ned.z < config_.minimum_beam_down_cosine) {
            return output;
        }

        const float corrected_hagl =
            range.current_distance_m * beam_ned.z + offset_ned.z;
        if (!std::isfinite(corrected_hagl) || corrected_hagl < 0.0F) {
            return output;
        }

        const float quality_fraction =
            static_cast<float>(range.signal_quality) / 100.0F;
        const float range_sigma =
            config_.base_range_sigma_m / quality_fraction;
        const float tilt_sine_squared =
            std::max(0.0F, 1.0F - beam_ned.z * beam_ned.z);
        const float attitude_sigma_component =
            range.current_distance_m * std::sqrt(tilt_sine_squared) *
            config_.attitude_sigma_rad;
        const float variance = std::max(
            config_.minimum_variance_m2,
            std::pow(range_sigma * beam_ned.z, 2.0F) +
                attitude_sigma_component * attitude_sigma_component);
        if (!std::isfinite(variance) || variance <= 0.0F) return output;

        output.hagl_m = corrected_hagl;
        output.hagl_variance_m2 = variance;
        output.vertical_beam_cosine = beam_ned.z;
        output.hagl_valid = true;

        // Smooth fade through the sensor's actual configured range. This has
        // no special case or hard switch at any fixed altitude such as 2 m.
        const float span = range.max_distance_m - range.min_distance_m;
        const float normalized_distance = std::clamp(
            (range.max_distance_m - range.current_distance_m) / span,
            0.0F, 1.0F);
        output.range_weight =
            normalized_distance * normalized_distance *
            (3.0F - 2.0F * normalized_distance);

        if (!has_ground_reference_) return output;
        const float z_tof = ground_reference_hagl_m_ - corrected_hagl;
        if (!std::isfinite(z_tof)) return output;
        if (have_previous_z_) {
            if (range.timestamp_sample <= previous_sample_time_us_) {
                return output;
            }
            const std::uint64_t gap_us =
                range.timestamp_sample - previous_sample_time_us_;
            if (gap_us > config_.max_kinematic_gap_us) {
                // A long dropout restarts the motion check, not the takeoff reference.
                previous_z_tof_m_ = z_tof;
                previous_sample_time_us_ = range.timestamp_sample;
                previous_variance_m2_ = variance;
            } else {
                const float dt_s = static_cast<float>(gap_us) * 1.0e-6F;
                const float expected_delta = predicted_vz_down_m_s * dt_s;
                const float measured_delta = z_tof - previous_z_tof_m_;
                const float combined_sigma = std::sqrt(
                    std::max(0.0F, variance + previous_variance_m2_));
                const float gate = config_.jump_base_gate_m +
                    config_.jump_rate_error_m_s * dt_s + 3.0F * combined_sigma;
                if (std::fabs(measured_delta - expected_delta) > gate) {
                    // A rejected return must not remain usable as HAGL or z.
                    output.hagl_m = msg::kInvalidFloat;
                    output.hagl_variance_m2 = msg::kInvalidFloat;
                    output.hagl_valid = false;
                    output.rejected_kinematic_jump = true;
                    return output;
                }
                previous_z_tof_m_ = z_tof;
                previous_sample_time_us_ = range.timestamp_sample;
                previous_variance_m2_ = variance;
            }
        } else {
            previous_z_tof_m_ = z_tof;
            previous_sample_time_us_ = range.timestamp_sample;
            previous_variance_m2_ = variance;
            have_previous_z_ = true;
        }

        output.z_tof_rel_m = z_tof;
        output.z_variance_m2 = variance;
        output.z_valid = output.range_weight > 0.0F;
        return output;
    }

    /** @brief Time-alignment/freshness check for a cached HAGL result. */
    [[nodiscard]] bool hagl_fresh(
        const RangefinderHeightResult& result,
        const std::uint64_t now_us) const noexcept
    {
        return config_.valid() && result.hagl_valid &&
               now_us >= result.timestamp_sample_us &&
               now_us - result.timestamp_sample_us < config_.max_sample_age_us;
    }

    void reset() noexcept
    {
        ground_reference_hagl_m_ = 0.0F;
        previous_z_tof_m_ = 0.0F;
        previous_variance_m2_ = 0.0F;
        previous_sample_time_us_ = 0U;
        has_ground_reference_ = false;
        have_previous_z_ = false;
    }

private:
    RangefinderHeightAidConfig config_{};
    float ground_reference_hagl_m_{0.0F};
    float previous_z_tof_m_{0.0F};
    float previous_variance_m2_{0.0F};
    std::uint64_t previous_sample_time_us_{0U};
    bool has_ground_reference_{false};
    bool have_previous_z_{false};
};

} // namespace shahbaz::modules::ekf
