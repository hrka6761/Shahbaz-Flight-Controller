/**
 * @file EkfEstimator.hpp
 * @brief Deterministic Host-testable IMU, barometer and ToF vertical estimator.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/math/Vector.hpp"
#include "shahbaz/modules/ekf/BaroHeightAid.hpp"
#include "shahbaz/modules/ekf/EkfCore.hpp"
#include "shahbaz/modules/ekf/RangefinderHeightAid.hpp"

namespace shahbaz::modules::ekf {

struct EkfEstimatorConfig final {
    EkfConfig core{};
    BaroHeightAidConfig barometer{};
    RangefinderHeightAidConfig rangefinder{};
    std::uint64_t max_imu_age_us{20000U};
    std::uint64_t max_land_age_us{250000U};
    std::uint64_t max_aiding_delay_us{50000U};
    float stationary_accel_error_m_s2{1.0F};
    float zero_gyro_variance{0.001F};
    float minimum_range_innovation_gate_m{0.75F};
    float range_innovation_sigma_gate{4.0F};
    float minimum_range_baro_gate_m{0.75F};
    float range_baro_sigma_gate{4.0F};
    float minimum_range_weight{0.02F};

    [[nodiscard]] bool valid() const noexcept
    {
        return core.valid() && barometer.valid() && rangefinder.valid() &&
               max_imu_age_us > 0U && max_land_age_us > 0U &&
               max_aiding_delay_us > 0U &&
               std::isfinite(stationary_accel_error_m_s2) &&
               stationary_accel_error_m_s2 > 0.0F &&
               std::isfinite(zero_gyro_variance) && zero_gyro_variance > 0.0F &&
               std::isfinite(minimum_range_innovation_gate_m) &&
               minimum_range_innovation_gate_m > 0.0F &&
               std::isfinite(range_innovation_sigma_gate) &&
               range_innovation_sigma_gate > 0.0F &&
               std::isfinite(minimum_range_baro_gate_m) &&
               minimum_range_baro_gate_m > 0.0F &&
               std::isfinite(range_baro_sigma_gate) &&
               range_baro_sigma_gate > 0.0F &&
               std::isfinite(minimum_range_weight) &&
               minimum_range_weight > 0.0F && minimum_range_weight <= 1.0F;
    }
};

/**
 * @brief Fuses timestamp-aligned aiding into the error-state EKF.
 *
 * The caller invokes process() once for each new SensorCombined sample. Sensor
 * measurements are consumed once by their sample timestamp. Measurements are
 * forward-compensated to the current IMU epoch with the estimated vertical
 * velocity and the corresponding velocity covariance; samples newer than the
 * current IMU epoch are held by the caller until a later IMU update.
 */
class EkfEstimator final {
public:
    explicit EkfEstimator(EkfEstimatorConfig config = {}) noexcept
        : config_(config),
          core_(config.core),
          barometer_aid_(config.barometer),
          rangefinder_aid_(config.rangefinder)
    {
    }

    [[nodiscard]] bool valid_config() const noexcept { return config_.valid(); }
    [[nodiscard]] const EkfCore& core() const noexcept { return core_; }
    [[nodiscard]] const BaroHeightAid& barometer_aid() const noexcept
    {
        return barometer_aid_;
    }
    [[nodiscard]] const RangefinderHeightAid& rangefinder_aid() const noexcept
    {
        return rangefinder_aid_;
    }

    [[nodiscard]] bool process(
        const msg::SensorCombined& imu,
        const msg::VehicleAirData& barometer,
        const msg::DistanceSensor& range,
        const msg::VehicleLandDetected& land,
        const std::uint64_t now_us,
        msg::VehicleAttitude& attitude_output,
        msg::VehicleLocalPosition& position_output) noexcept
    {
        attitude_output = msg::VehicleAttitude{};
        position_output = msg::VehicleLocalPosition{};

        if (!config_.valid() || !imu.valid ||
            (imu.valid_flags & 0x03U) != 0x03U ||
            now_us < imu.timestamp_sample ||
            now_us - imu.timestamp_sample >= config_.max_imu_age_us ||
            (imu.timestamp != 0U && now_us < imu.timestamp) ||
            (have_imu_timestamp_ && imu.timestamp_sample <= last_imu_timestamp_us_)) {
            invalidate_aiding_for_bad_imu(barometer, range, now_us);
            return false;
        }

        const math::Vector3f gyro_rate{
            imu.gyro_rad[0U], imu.gyro_rad[1U], imu.gyro_rad[2U]};
        const math::Vector3f specific_force{
            imu.accel_m_s2[0U], imu.accel_m_s2[1U], imu.accel_m_s2[2U]};
        const float gyro_dt = imu.gyro_integral_dt_s;
        const float accel_dt = imu.accel_integral_dt_s;
        const float dt = 0.5F * (gyro_dt + accel_dt);
        if (!gyro_rate.is_finite() || !specific_force.is_finite() ||
            !std::isfinite(gyro_dt) || !std::isfinite(accel_dt) ||
            gyro_dt <= 0.0F || accel_dt <= 0.0F ||
            std::fabs(gyro_dt - accel_dt) > std::max(0.0005F, dt * 0.20F) ||
            !std::isfinite(dt) || dt <= 0.0F ||
            dt > config_.core.maximum_predict_dt_s) {
            invalidate_aiding_for_bad_imu(barometer, range, now_us);
            return false;
        }

        const math::Vector3f delta_angle{
            imu.delta_angle_rad[0U], imu.delta_angle_rad[1U], imu.delta_angle_rad[2U]};
        const math::Vector3f delta_velocity{
            imu.delta_velocity_m_s[0U],
            imu.delta_velocity_m_s[1U],
            imu.delta_velocity_m_s[2U]};
        const bool integrated_delta_valid =
            delta_angle.is_finite() && delta_velocity.is_finite();

        math::Vector3f gyro_for_update = gyro_rate;
        math::Vector3f force_for_update = specific_force;
        bool predicted = false;
        if (integrated_delta_valid) {
            gyro_for_update = delta_angle / gyro_dt;
            force_for_update = delta_velocity / accel_dt;
            const ImuDelta delta{
                imu.timestamp_sample >= static_cast<std::uint64_t>(dt * 1.0e6F)
                    ? imu.timestamp_sample - static_cast<std::uint64_t>(dt * 1.0e6F)
                    : 0U,
                imu.timestamp_sample,
                dt,
                delta_angle,
                delta_velocity,
                true
            };
            predicted = gyro_for_update.is_finite() && force_for_update.is_finite() &&
                        core_.predict(delta);
        } else {
            predicted = core_.predict(gyro_rate, specific_force, dt);
        }
        if (!predicted) {
            invalidate_aiding_for_bad_imu(barometer, range, now_us);
            return false;
        }

        last_imu_timestamp_us_ = imu.timestamp_sample;
        have_imu_timestamp_ = true;
        last_acceleration_down_m_s2_ = acceleration_down(force_for_update);

        // Gravity corrects roll/pitch; the gravity vector cannot observe yaw.
        (void)core_.update_gravity(force_for_update);
        const bool land_fresh = is_fresh(
            land.timestamp_sample, now_us, config_.max_land_age_us) && land.valid;
        const bool stationary = land_fresh &&
            (land.ground_contact || land.landed) &&
            gyro_for_update.norm() <= 0.15F &&
            std::fabs(force_for_update.norm() - config_.core.gravity_m_s2) <=
                config_.stationary_accel_error_m_s2;
        (void)core_.zero_gyro_update(
            gyro_for_update, config_.zero_gyro_variance, stationary);

        if (!attitude_history_.push(imu.timestamp_sample, core_.state().q)) {
            // A duplicate or out-of-order IMU timestamp must not create a
            // second attitude entry for a delayed range sample.
            invalidate_aiding_for_bad_imu(barometer, range, now_us);
            return false;
        }

        update_range_measurement(range, land, now_us, imu.timestamp_sample);
        update_barometer_measurement(
            barometer, now_us, imu.timestamp_sample, land, land_fresh, stationary);

        fuse_range_measurement(now_us, imu.timestamp_sample);

        publish_outputs(
            now_us, imu.timestamp_sample, attitude_output, position_output);
        return true;
    }

    void reset() noexcept
    {
        core_.reset();
        barometer_aid_.reset();
        rangefinder_aid_.reset();
        attitude_history_.clear();
        last_imu_timestamp_us_ = 0U;
        last_baro_sample_timestamp_us_ = 0U;
        last_range_sample_timestamp_us_ = 0U;
        last_range_fused_timestamp_us_ = 0U;
        last_baro_measurement_timestamp_us_ = 0U;
        last_baro_z_down_m_ = msg::kInvalidFloat;
        last_baro_variance_m2_ = msg::kInvalidFloat;
        last_acceleration_down_m_s2_ = msg::kInvalidFloat;
        last_range_result_ = RangefinderHeightResult{};
        have_imu_timestamp_ = false;
        have_baro_sample_timestamp_ = false;
        have_range_sample_timestamp_ = false;
        have_baro_measurement_ = false;
        have_range_result_ = false;
        range_z_usable_ = false;
    }

private:
    [[nodiscard]] static bool is_fresh(
        const std::uint64_t sample_time_us,
        const std::uint64_t now_us,
        const std::uint64_t maximum_age_us) noexcept
    {
        return now_us >= sample_time_us &&
               now_us - sample_time_us < maximum_age_us;
    }

    [[nodiscard]] float acceleration_down(
        const math::Vector3f specific_force_body) const noexcept
    {
        const auto& q = core_.state().q;
        const math::Vector3f q_vector{q[1U], q[2U], q[3U]};
        const math::Vector3f twice_cross = 2.0F * q_vector.cross(specific_force_body);
        const math::Vector3f ned_force =
            specific_force_body + q[0U] * twice_cross + q_vector.cross(twice_cross);
        return ned_force.z + config_.core.gravity_m_s2 -
               core_.state().accel_z_bias;
    }

    void invalidate_aiding_for_bad_imu(
        const msg::VehicleAirData& barometer,
        const msg::DistanceSensor& range,
        const std::uint64_t now_us) noexcept
    {
        if (!barometer.valid ||
            !is_fresh(barometer.timestamp_sample, now_us, config_.barometer.max_age_us)) {
            have_baro_measurement_ = false;
        }
        if (!range.valid ||
            !is_fresh(range.timestamp_sample, now_us, config_.rangefinder.max_sample_age_us)) {
            have_range_result_ = false;
            range_z_usable_ = false;
            last_range_result_ = RangefinderHeightResult{};
        }
    }

    void update_range_measurement(
        const msg::DistanceSensor& range,
        const msg::VehicleLandDetected& land,
        const std::uint64_t now_us,
        const std::uint64_t imu_time_us) noexcept
    {
        if (!range.valid) {
            have_range_result_ = false;
            range_z_usable_ = false;
            last_range_result_ = RangefinderHeightResult{};
            return;
        }

        if (!is_fresh(
                range.timestamp_sample, now_us, config_.rangefinder.max_sample_age_us)) {
            have_range_result_ = false;
            range_z_usable_ = false;
            last_range_result_ = RangefinderHeightResult{};
            return;
        }
        if (range.timestamp_sample > imu_time_us) return;

        if (have_range_sample_timestamp_ &&
            range.timestamp_sample < last_range_sample_timestamp_us_) {
            have_range_result_ = false;
            range_z_usable_ = false;
            last_range_result_ = RangefinderHeightResult{};
            return;
        }
        if (have_range_sample_timestamp_ &&
            range.timestamp_sample == last_range_sample_timestamp_us_) {
            return;
        }

        last_range_sample_timestamp_us_ = range.timestamp_sample;
        have_range_sample_timestamp_ = true;
        const std::uint64_t delay_us = imu_time_us - range.timestamp_sample;
        if (delay_us > config_.max_aiding_delay_us) {
            have_range_result_ = false;
            range_z_usable_ = false;
            last_range_result_ = RangefinderHeightResult{};
            return;
        }

        TimedMeasurement<std::array<float, 4U>> attitude_at_range{};
        if (!attitude_history_.latest_at_or_before(
                range.timestamp_sample, attitude_at_range)) {
            have_range_result_ = false;
            range_z_usable_ = false;
            last_range_result_ = RangefinderHeightResult{};
            return;
        }

        msg::VehicleAttitude delayed_attitude{};
        delayed_attitude.timestamp = now_us;
        delayed_attitude.timestamp_sample = attitude_at_range.timestamp_sample_us;
        for (std::size_t i = 0U; i < 4U; ++i) {
            delayed_attitude.q[i] = attitude_at_range.value[i];
        }
        delayed_attitude.valid = true;

        RangefinderHeightResult result = rangefinder_aid_.evaluate(
            range, delayed_attitude, now_us, core_.state().vz_down);
        if (result.rejected_kinematic_jump || !result.hagl_valid) {
            have_range_result_ = false;
            range_z_usable_ = false;
            last_range_result_ = RangefinderHeightResult{};
            return;
        }

        const bool land_matches_sample =
            land.valid && (land.ground_contact || land.landed) &&
            is_fresh(land.timestamp_sample, now_us, config_.max_land_age_us) &&
            land.timestamp_sample <= range.timestamp_sample &&
            range.timestamp_sample - land.timestamp_sample <= config_.max_land_age_us;
        if (!rangefinder_aid_.has_ground_reference() && land_matches_sample) {
            (void)rangefinder_aid_.capture_ground_reference(result, land);
            // The reference sample defines z=0; it is not also a displacement.
            result.z_valid = false;
        }

        last_range_result_ = result;
        have_range_result_ = true;
        range_z_usable_ = result.z_valid;
    }

    void update_barometer_measurement(
        const msg::VehicleAirData& barometer,
        const std::uint64_t now_us,
        const std::uint64_t imu_time_us,
        const msg::VehicleLandDetected& land,
        const bool land_fresh,
        const bool stationary) noexcept
    {
        if (!barometer.valid) {
            have_baro_measurement_ = false;
            return;
        }
        if (!is_fresh(
                barometer.timestamp_sample, now_us, config_.barometer.max_age_us)) {
            have_baro_measurement_ = false;
            return;
        }
        if (barometer.timestamp_sample > imu_time_us) return;

        if (have_baro_sample_timestamp_ &&
            barometer.timestamp_sample < last_baro_sample_timestamp_us_) {
            have_baro_measurement_ = false;
            return;
        }
        if (have_baro_sample_timestamp_ &&
            barometer.timestamp_sample == last_baro_sample_timestamp_us_) {
            return;
        }

        last_baro_sample_timestamp_us_ = barometer.timestamp_sample;
        have_baro_sample_timestamp_ = true;
        const std::uint64_t delay_us = imu_time_us - barometer.timestamp_sample;
        if (delay_us > config_.max_aiding_delay_us) {
            have_baro_measurement_ = false;
            return;
        }

        const float delay_s = static_cast<float>(delay_us) * 1.0e-6F;
        const float predicted_z_at_sample =
            core_.state().z_down - core_.state().vz_down * delay_s;
        const float predicted_variance_at_sample = std::max(
            0.0F,
            core_.covariance_at(4U, 4U) +
                delay_s * delay_s * core_.covariance_at(3U, 3U) -
                2.0F * delay_s * core_.covariance_at(4U, 3U));

        const bool hagl_valid = have_range_result_ &&
            rangefinder_aid_.hagl_fresh(last_range_result_, now_us);
        const BaroHeightResult result = barometer_aid_.evaluate(
            barometer,
            now_us,
            predicted_z_at_sample,
            predicted_variance_at_sample,
            hagl_valid ? last_range_result_.hagl_m : msg::kInvalidFloat,
            hagl_valid,
            land_fresh && (land.ground_contact || land.landed),
            stationary);

        if (!result.valid) {
            have_baro_measurement_ = false;
            return;
        }

        const float z_at_imu = result.z_down_m + core_.state().vz_down * delay_s;
        const float variance_at_imu = result.variance_m2 +
            delay_s * delay_s * core_.covariance_at(3U, 3U);
        if (!core_.update_baro(z_at_imu, variance_at_imu)) {
            have_baro_measurement_ = false;
            return;
        }

        // Store the measurement at the fusion epoch. The source sample may
        // be delayed; keeping its unshifted value with a current-epoch time
        // would apply the delay compensation twice during cross-source checks.
        last_baro_z_down_m_ = z_at_imu;
        last_baro_variance_m2_ = variance_at_imu;
        last_baro_measurement_timestamp_us_ = barometer.timestamp_sample;
        last_baro_fused_imu_timestamp_us_ = imu_time_us;
        have_baro_measurement_ = true;
    }

    void fuse_range_measurement(
        const std::uint64_t now_us,
        const std::uint64_t imu_time_us) noexcept
    {
        if (!have_range_result_ || !range_z_usable_ ||
            last_range_result_.timestamp_sample_us <= last_range_fused_timestamp_us_ ||
            !rangefinder_aid_.hagl_fresh(last_range_result_, now_us)) {
            return;
        }

        const std::uint64_t sample_time = last_range_result_.timestamp_sample_us;
        last_range_fused_timestamp_us_ = sample_time;
        const float weight = last_range_result_.range_weight;
        if (!std::isfinite(weight) || weight < config_.minimum_range_weight ||
            weight > 1.0F || imu_time_us < sample_time) {
            range_z_usable_ = false;
            return;
        }

        const float delay_s =
            static_cast<float>(imu_time_us - sample_time) * 1.0e-6F;
        const float time_variance =
            delay_s * delay_s * core_.covariance_at(3U, 3U);
        const float measurement_variance =
            last_range_result_.z_variance_m2 / (weight * weight) + time_variance;
        const float measurement_z =
            last_range_result_.z_tof_rel_m + core_.state().vz_down * delay_s;
        if (!std::isfinite(measurement_variance) || measurement_variance <= 0.0F ||
            !std::isfinite(measurement_z)) {
            range_z_usable_ = false;
            return;
        }

        // Cross-sensor consistency is checked at the same IMU epoch. HAGL is
        // retained independently if only the relative-z aid is inconsistent.
        if (have_baro_measurement_ &&
            is_fresh(last_baro_measurement_timestamp_us_, now_us,
                     config_.barometer.max_age_us)) {
            const float baro_delay_s =
                static_cast<float>(imu_time_us - last_baro_fused_imu_timestamp_us_) *
                1.0e-6F;
            const float baro_z_at_imu =
                last_baro_z_down_m_ + core_.state().vz_down * baro_delay_s;
            const float baro_variance_at_imu =
                last_baro_variance_m2_ +
                baro_delay_s * baro_delay_s * core_.covariance_at(3U, 3U);
            const float disagreement = std::fabs(measurement_z - baro_z_at_imu);
            const float consistency_gate = std::max(
                config_.minimum_range_baro_gate_m,
                config_.range_baro_sigma_gate *
                    std::sqrt(std::max(0.0F, measurement_variance +
                                             baro_variance_at_imu)));
            if (!std::isfinite(disagreement) || disagreement > consistency_gate) {
                range_z_usable_ = false;
                return;
            }
        }

        const float innovation = measurement_z - core_.state().z_down;
        const float innovation_gate = std::max(
            config_.minimum_range_innovation_gate_m,
            config_.range_innovation_sigma_gate *
                std::sqrt(std::max(
                    0.0F, measurement_variance + core_.covariance_at(4U, 4U))));
        if (!std::isfinite(innovation) || std::fabs(innovation) > innovation_gate ||
            !core_.update_height_down(measurement_z, measurement_variance)) {
            range_z_usable_ = false;
        }
    }

    void publish_outputs(
        const std::uint64_t now_us,
        const std::uint64_t imu_time_us,
        msg::VehicleAttitude& attitude_output,
        msg::VehicleLocalPosition& position_output) const noexcept
    {
        const auto& state = core_.state();
        bool quaternion_finite = true;
        for (const float value : state.q) {
            quaternion_finite = quaternion_finite && std::isfinite(value);
        }
        attitude_output.timestamp = now_us;
        attitude_output.timestamp_sample = imu_time_us;
        if (quaternion_finite) {
            for (std::size_t i = 0U; i < 4U; ++i) {
                attitude_output.q[i] = state.q[i];
            }
            attitude_output.valid = true;
        }

        const bool baro_valid = have_baro_measurement_ &&
            is_fresh(last_baro_measurement_timestamp_us_, now_us,
                     config_.barometer.max_age_us);
        const bool range_fresh = have_range_result_ &&
            rangefinder_aid_.hagl_fresh(last_range_result_, now_us);
        const bool hagl_valid = range_fresh && std::isfinite(last_range_result_.hagl_m);
        const bool range_z_valid = range_fresh && range_z_usable_ &&
                                   last_range_result_.z_valid;
        const bool z_valid = baro_valid || range_z_valid;

        position_output.timestamp = now_us;
        position_output.timestamp_sample = imu_time_us;
        if (z_valid) {
            const float z_variance = core_.covariance_at(4U, 4U);
            const float vz_variance = core_.covariance_at(3U, 3U);
            if (std::isfinite(state.z_down) && std::isfinite(state.vz_down) &&
                std::isfinite(z_variance) && z_variance >= 0.0F &&
                std::isfinite(vz_variance) && vz_variance >= 0.0F &&
                std::isfinite(last_acceleration_down_m_s2_)) {
                position_output.z_m = state.z_down;
                position_output.z_uncertainty_m = std::sqrt(z_variance);
                position_output.vz_m_s = state.vz_down;
                position_output.vz_uncertainty_m_s = std::sqrt(vz_variance);
                position_output.az_m_s2 = last_acceleration_down_m_s2_;
                position_output.z_valid = true;
                position_output.vz_valid = true;
            }
        }
        if (hagl_valid) {
            position_output.hagl_m = last_range_result_.hagl_m;
            position_output.hagl_uncertainty_m =
                std::sqrt(last_range_result_.hagl_variance_m2);
            position_output.hagl_valid =
                std::isfinite(position_output.hagl_uncertainty_m);
        }
        if (position_output.z_valid && range_z_valid) {
            position_output.quality = last_range_result_.signal_quality;
        } else if (position_output.z_valid) {
            // A live barometer may keep z valid while ToF is rejected or only
            // usable for HAGL; do not report the rejected ToF quality for z.
            position_output.quality = 60U;
        } else if (position_output.hagl_valid) {
            position_output.quality = last_range_result_.signal_quality;
        }
        position_output.valid =
            position_output.z_valid || position_output.vz_valid ||
            position_output.hagl_valid;
    }

    EkfEstimatorConfig config_{};
    EkfCore core_{};
    BaroHeightAid barometer_aid_{};
    RangefinderHeightAid rangefinder_aid_{};
    DelayedMeasurementBuffer<std::array<float, 4U>, 32U> attitude_history_{};
    RangefinderHeightResult last_range_result_{};
    std::uint64_t last_imu_timestamp_us_{0U};
    std::uint64_t last_baro_sample_timestamp_us_{0U};
    std::uint64_t last_range_sample_timestamp_us_{0U};
    std::uint64_t last_range_fused_timestamp_us_{0U};
    std::uint64_t last_baro_measurement_timestamp_us_{0U};
    std::uint64_t last_baro_fused_imu_timestamp_us_{0U};
    float last_baro_z_down_m_{msg::kInvalidFloat};
    float last_baro_variance_m2_{msg::kInvalidFloat};
    float last_acceleration_down_m_s2_{msg::kInvalidFloat};
    bool have_imu_timestamp_{false};
    bool have_baro_sample_timestamp_{false};
    bool have_range_sample_timestamp_{false};
    bool have_baro_measurement_{false};
    bool have_range_result_{false};
    bool range_z_usable_{false};
};

} // namespace shahbaz::modules::ekf
