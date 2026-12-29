/**
 * @file Sensors.hpp
 * @brief Sensor validation, calibrated IMU integration and relative air data.
 *
 * The module depends only on message contracts, math/calibration libraries and
 * the generic uORB topic interface. Concrete sensor drivers stay outside it.
 */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/math/Vector.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/sensor_calibration/Calibration.hpp"

namespace shahbaz::modules::sensors {

struct DataValidatorConfig final {
    std::uint64_t max_age_us{250000U};
    std::uint64_t stuck_timeout_us{250000U};
    float epsilon{1.0e-6F};

    [[nodiscard]] bool valid() const noexcept
    {
        return max_age_us > 0U && stuck_timeout_us > 0U &&
               std::isfinite(epsilon) && epsilon >= 0.0F;
    }
};

/**
 * @brief Validates one independent sensor stream without dynamic allocation.
 *
 * Construct one validator per stream (for example accel, gyro, barometer and
 * hygrometer). A stream is healthy only while samples are fresh and at least
 * one value changes within the configured stuck timeout.
 */
class DataValidator final {
public:
    explicit DataValidator(DataValidatorConfig config = {}) noexcept
        : config_(config)
    {
    }

    [[nodiscard]] bool check(
        const float* values,
        const float* minimum,
        const float* maximum,
        const std::size_t count,
        const std::uint64_t sample_time_us,
        const std::uint64_t now_us) noexcept
    {
        if (!config_.valid() || values == nullptr || minimum == nullptr ||
            maximum == nullptr || count == 0U || count > last_values_.size() ||
            now_us < sample_time_us ||
            now_us - sample_time_us >= config_.max_age_us ||
            (have_sample_time_ && sample_time_us <= last_sample_time_us_) ||
            (has_sample_ && now_us < last_receive_time_us_)) {
            has_sample_ = false;
            return false;
        }

        for (std::size_t index = 0U; index < count; ++index) {
            if (!std::isfinite(values[index]) || !std::isfinite(minimum[index]) ||
                !std::isfinite(maximum[index]) || minimum[index] > maximum[index] ||
                values[index] < minimum[index] || values[index] > maximum[index]) {
                has_sample_ = false;
                return false;
            }
        }

        bool changed = !initialized_ || count != count_;
        if (!changed) {
            for (std::size_t index = 0U; index < count; ++index) {
                if (std::fabs(values[index] - last_values_[index]) > config_.epsilon) {
                    changed = true;
                    break;
                }
            }
        }

        if (changed) {
            for (std::size_t index = 0U; index < count; ++index) {
                last_values_[index] = values[index];
            }
            count_ = count;
            last_change_time_us_ = now_us;
            initialized_ = true;
        }

        last_sample_time_us_ = sample_time_us;
        have_sample_time_ = true;
        last_receive_time_us_ = now_us;
        has_sample_ = true;
        return is_healthy(now_us);
    }

    [[nodiscard]] bool is_healthy(const std::uint64_t now_us) const noexcept
    {
        return config_.valid() && initialized_ && has_sample_ &&
               now_us >= last_receive_time_us_ && now_us >= last_change_time_us_ &&
               now_us - last_receive_time_us_ < config_.max_age_us &&
               now_us - last_change_time_us_ < config_.stuck_timeout_us;
    }

    void reset() noexcept
    {
        last_values_.fill(0.0F);
        count_ = 0U;
        last_sample_time_us_ = 0U;
        last_receive_time_us_ = 0U;
        last_change_time_us_ = 0U;
        initialized_ = false;
        has_sample_ = false;
        have_sample_time_ = false;
    }

    void invalidate() noexcept { has_sample_ = false; }

    [[nodiscard]] std::uint64_t last_sample_time_us() const noexcept
    {
        return have_sample_time_ ? last_sample_time_us_ : 0U;
    }

private:
    DataValidatorConfig config_;
    std::array<float, 6U> last_values_{};
    std::size_t count_{0U};
    std::uint64_t last_sample_time_us_{0U};
    std::uint64_t last_receive_time_us_{0U};
    std::uint64_t last_change_time_us_{0U};
    bool initialized_{false};
    bool has_sample_{false};
    bool have_sample_time_{false};
};

struct SensorHealthStatus final {
    bool accel_valid{false};
    bool gyro_valid{false};
    bool baro_valid{false};
    bool distance_valid{false};
    bool hygrometer_valid{false};

    [[nodiscard]] bool imu_valid() const noexcept
    {
        return accel_valid && gyro_valid;
    }
};

/**
 * @brief Independent freshness, range and stuck checks for each sensor stream.
 *
 * Accelerometer and gyro have separate state. Barometer pressure/temperature,
 * distance and SHT30 data cannot overwrite or invalidate one another.
 */
struct SensorValidatorsConfig final {
    DataValidatorConfig accelerometer{250000U, 250000U, 1.0e-3F};
    DataValidatorConfig gyroscope{250000U, 250000U, 1.0e-4F};
    DataValidatorConfig barometer{250000U, 250000U, 0.1F};
    DataValidatorConfig distance{250000U, 250000U, 1.0e-3F};
    DataValidatorConfig hygrometer{250000U, 250000U, 1.0e-2F};
};

/**
 * @brief Runs independent health checks for every sensor stream.
 *
 * Tolerances are per sensor type because their units and quantization differ.
 * Callers may override the defaults using SensorValidatorsConfig.
 */
class SensorValidators final {
public:
    explicit SensorValidators(SensorValidatorsConfig config = {}) noexcept
        : accel_(config.accelerometer), gyro_(config.gyroscope),
          baro_(config.barometer), distance_(config.distance),
          hygrometer_(config.hygrometer)
    {
    }

    /** @brief Compatibility/testing constructor that applies one policy to all streams. */
    explicit SensorValidators(const DataValidatorConfig config) noexcept
        : accel_(config), gyro_(config), baro_(config),
          distance_(config), hygrometer_(config)
    {
    }

    [[nodiscard]] bool validate(msg::SensorAccel& sample, const std::uint64_t now_us) noexcept
    {
        constexpr float minimum[3U]{-156.9064F, -156.9064F, -156.9064F};
        constexpr float maximum[3U]{156.9064F, 156.9064F, 156.9064F};
        sample.valid = sample.valid && !sample.clipping &&
            accel_.check(sample.xyz_m_s2, minimum, maximum, 3U,
                         sample.timestamp_sample, now_us);
        if (!sample.valid) accel_.invalidate();
        return sample.valid;
    }

    [[nodiscard]] bool validate(msg::SensorGyro& sample, const std::uint64_t now_us) noexcept
    {
        constexpr float kMaxRate = 34.906586F; // 2000 deg/s, MPU6050 full scale.
        constexpr float minimum[3U]{-kMaxRate, -kMaxRate, -kMaxRate};
        constexpr float maximum[3U]{kMaxRate, kMaxRate, kMaxRate};
        sample.valid = sample.valid && !sample.clipping &&
            gyro_.check(sample.xyz_rad_s, minimum, maximum, 3U,
                        sample.timestamp_sample, now_us);
        if (!sample.valid) gyro_.invalidate();
        return sample.valid;
    }

    [[nodiscard]] bool validate(msg::SensorBaro& sample, const std::uint64_t now_us) noexcept
    {
        const float values[2U]{sample.pressure_pa, sample.temperature_c};
        constexpr float minimum[2U]{1000.0F, -40.0F};
        constexpr float maximum[2U]{120000.0F, 85.0F};
        sample.valid = sample.valid &&
            baro_.check(values, minimum, maximum, 2U, sample.timestamp_sample, now_us);
        if (!sample.valid) baro_.invalidate();
        return sample.valid;
    }

    [[nodiscard]] bool validate(msg::DistanceSensor& sample, const std::uint64_t now_us) noexcept
    {
        const float values[1U]{sample.current_distance_m};
        const float minimum[1U]{sample.min_distance_m};
        const float maximum[1U]{sample.max_distance_m};
        const bool range_config_valid =
            std::isfinite(sample.min_distance_m) &&
            std::isfinite(sample.max_distance_m) &&
            sample.min_distance_m >= 0.0F &&
            sample.max_distance_m > sample.min_distance_m;
        sample.valid = sample.valid && sample.range_status == 0U &&
            sample.signal_quality > 0U && sample.signal_quality <= 100U &&
            range_config_valid &&
            distance_.check(values, minimum, maximum, 1U,
                            sample.timestamp_sample, now_us);
        if (!sample.valid) distance_.invalidate();
        return sample.valid;
    }

    [[nodiscard]] bool validate(msg::SensorHygrometer& sample, const std::uint64_t now_us) noexcept
    {
        const float values[2U]{sample.temperature_c, sample.humidity_rh};
        constexpr float minimum[2U]{-45.0F, 0.0F};
        constexpr float maximum[2U]{130.0F, 100.0F};
        sample.valid = sample.valid &&
            hygrometer_.check(values, minimum, maximum, 2U,
                              sample.timestamp_sample, now_us);
        if (!sample.valid) hygrometer_.invalidate();
        return sample.valid;
    }

    /**
     * @brief Validates and publishes the updated sample, including valid=false on rejection.
     *
     * The message type selects the independent validator overload at compile time.
     */
    template <typename Message>
    [[nodiscard]] bool validate_and_publish(
        Message& sample,
        const std::uint64_t now_us,
        middleware::uorb::Topic<Message>& topic) noexcept
    {
        const bool valid = validate(sample, now_us);
        (void)topic.publish(sample);
        set_invalid_publication_state(sample, !valid);
        return valid;
    }

    /** @brief Publishes one invalid sample when its stream crosses a health timeout. */
    [[nodiscard]] bool poll(
        const std::uint64_t now_us,
        middleware::uorb::Topic<msg::SensorAccel>& topic) noexcept
    {
        return publish_invalid_if_unhealthy(accel_, accel_invalid_published_, now_us, topic);
    }

    [[nodiscard]] bool poll(
        const std::uint64_t now_us,
        middleware::uorb::Topic<msg::SensorGyro>& topic) noexcept
    {
        return publish_invalid_if_unhealthy(gyro_, gyro_invalid_published_, now_us, topic);
    }

    [[nodiscard]] bool poll(
        const std::uint64_t now_us,
        middleware::uorb::Topic<msg::SensorBaro>& topic) noexcept
    {
        return publish_invalid_if_unhealthy(baro_, baro_invalid_published_, now_us, topic);
    }

    [[nodiscard]] bool poll(
        const std::uint64_t now_us,
        middleware::uorb::Topic<msg::DistanceSensor>& topic) noexcept
    {
        return publish_invalid_if_unhealthy(distance_, distance_invalid_published_, now_us, topic);
    }

    [[nodiscard]] bool poll(
        const std::uint64_t now_us,
        middleware::uorb::Topic<msg::SensorHygrometer>& topic) noexcept
    {
        return publish_invalid_if_unhealthy(
            hygrometer_, hygrometer_invalid_published_, now_us, topic);
    }

    /** @brief Polls all five topics and emits one invalid message per unhealthy transition. */
    [[nodiscard]] SensorHealthStatus poll_and_publish(
        const std::uint64_t now_us,
        middleware::uorb::Topic<msg::SensorAccel>& accel_topic,
        middleware::uorb::Topic<msg::SensorGyro>& gyro_topic,
        middleware::uorb::Topic<msg::SensorBaro>& baro_topic,
        middleware::uorb::Topic<msg::DistanceSensor>& distance_topic,
        middleware::uorb::Topic<msg::SensorHygrometer>& hygrometer_topic) noexcept
    {
        (void)poll(now_us, accel_topic);
        (void)poll(now_us, gyro_topic);
        (void)poll(now_us, baro_topic);
        (void)poll(now_us, distance_topic);
        (void)poll(now_us, hygrometer_topic);
        return status(now_us);
    }

    [[nodiscard]] SensorHealthStatus status(const std::uint64_t now_us) const noexcept
    {
        return {
            accel_.is_healthy(now_us),
            gyro_.is_healthy(now_us),
            baro_.is_healthy(now_us),
            distance_.is_healthy(now_us),
            hygrometer_.is_healthy(now_us)
        };
    }

    void reset() noexcept
    {
        accel_.reset();
        gyro_.reset();
        baro_.reset();
        distance_.reset();
        hygrometer_.reset();
    }

private:
    void set_invalid_publication_state(const msg::SensorAccel&, const bool invalid) noexcept
    {
        accel_invalid_published_ = invalid;
    }
    void set_invalid_publication_state(const msg::SensorGyro&, const bool invalid) noexcept
    {
        gyro_invalid_published_ = invalid;
    }
    void set_invalid_publication_state(const msg::SensorBaro&, const bool invalid) noexcept
    {
        baro_invalid_published_ = invalid;
    }
    void set_invalid_publication_state(const msg::DistanceSensor&, const bool invalid) noexcept
    {
        distance_invalid_published_ = invalid;
    }
    void set_invalid_publication_state(const msg::SensorHygrometer&, const bool invalid) noexcept
    {
        hygrometer_invalid_published_ = invalid;
    }

    template <typename Message>
    [[nodiscard]] static bool publish_invalid_if_unhealthy(
        const DataValidator& validator,
        bool& invalid_published,
        const std::uint64_t now_us,
        middleware::uorb::Topic<Message>& topic) noexcept
    {
        if (validator.is_healthy(now_us)) {
            invalid_published = false;
            return false;
        }
        if (invalid_published) {
            return false;
        }
        Message invalid{};
        invalid.timestamp = now_us;
        invalid.timestamp_sample = validator.last_sample_time_us();
        (void)topic.publish(invalid);
        invalid_published = true;
        return true;
    }

    DataValidator accel_;
    DataValidator gyro_;
    DataValidator baro_;
    DataValidator distance_;
    DataValidator hygrometer_;
    bool accel_invalid_published_{false};
    bool gyro_invalid_published_{false};
    bool baro_invalid_published_{false};
    bool distance_invalid_published_{false};
    bool hygrometer_invalid_published_{false};
};

/** @brief Configurable time bounds for high-rate IMU integration. */
struct VehicleIMUConfig final {
    std::uint64_t max_sample_age_us{250000U};
    std::uint64_t max_integration_interval_us{10000U};
    std::uint64_t publish_interval_us{4000U}; // 250 Hz from a 1 kHz input stream.

    [[nodiscard]] bool valid() const noexcept
    {
        return max_sample_age_us > 0U && max_integration_interval_us > 0U &&
               publish_interval_us > 0U;
    }
};

/**
 * @brief Applies calibration/FRD rotation and trapezoidally integrates each IMU interval.
 *
 * Delta velocity is the integral of calibrated specific force in body FRD;
 * gravity removal and navigation-frame rotation belong to the estimator.
 */
class VehicleIMU final {
public:
    explicit VehicleIMU(
        sensor_calibration::AccelerometerCalibration accel =
            sensor_calibration::AccelerometerCalibration{},
        sensor_calibration::GyroscopeCalibration gyro =
            sensor_calibration::GyroscopeCalibration{},
        VehicleIMUConfig config = {}) noexcept
        : accel_(accel), gyro_(gyro), config_(config)
    {
    }

    [[nodiscard]] bool process(
        const msg::SensorAccel& accel,
        const msg::SensorGyro& gyro,
        const std::uint64_t now_us,
        msg::SensorCombined& output) noexcept
    {
        output = msg::SensorCombined{};
        output.timestamp = now_us;
        output.timestamp_sample = accel.timestamp_sample;

        if (!config_.valid() || !accel.valid || !gyro.valid ||
            accel.clipping || gyro.clipping ||
            accel.timestamp_sample != gyro.timestamp_sample ||
            now_us < accel.timestamp_sample ||
            now_us - accel.timestamp_sample >= config_.max_sample_age_us) {
            return false;
        }

        math::Vector3f calibrated_accel{};
        math::Vector3f calibrated_gyro{};
        if (!accel_.apply(
                {accel.xyz_m_s2[0U], accel.xyz_m_s2[1U], accel.xyz_m_s2[2U]},
                calibrated_accel) ||
            !gyro_.apply(
                {gyro.xyz_rad_s[0U], gyro.xyz_rad_s[1U], gyro.xyz_rad_s[2U]},
                calibrated_gyro)) {
            return false;
        }

        float dt_s = 0.0F;
        math::Vector3f delta_angle{};
        math::Vector3f delta_velocity{};
        if (have_previous_) {
            if (accel.timestamp_sample <= previous_sample_time_us_) {
                return false;
            }
            const std::uint64_t interval_us =
                accel.timestamp_sample - previous_sample_time_us_;
            if (interval_us > config_.max_integration_interval_us) {
                remember_sample(calibrated_accel, calibrated_gyro, accel.timestamp_sample);
                return false;
            }

            dt_s = static_cast<float>(interval_us) * 1.0e-6F;
            if (!std::isfinite(dt_s) || dt_s <= 0.0F) {
                return false;
            }
            delta_angle = (previous_gyro_ + calibrated_gyro) * (0.5F * dt_s);
            delta_velocity = (previous_accel_ + calibrated_accel) * (0.5F * dt_s);
            if (!delta_angle.is_finite() || !delta_velocity.is_finite()) {
                return false;
            }
        }

        output.gyro_rad[0U] = calibrated_gyro.x;
        output.gyro_rad[1U] = calibrated_gyro.y;
        output.gyro_rad[2U] = calibrated_gyro.z;
        output.accel_m_s2[0U] = calibrated_accel.x;
        output.accel_m_s2[1U] = calibrated_accel.y;
        output.accel_m_s2[2U] = calibrated_accel.z;
        output.gyro_integral_dt_s = dt_s;
        output.accel_integral_dt_s = dt_s;
        output.delta_angle_rad[0U] = delta_angle.x;
        output.delta_angle_rad[1U] = delta_angle.y;
        output.delta_angle_rad[2U] = delta_angle.z;
        output.delta_velocity_m_s[0U] = delta_velocity.x;
        output.delta_velocity_m_s[1U] = delta_velocity.y;
        output.delta_velocity_m_s[2U] = delta_velocity.z;
        output.valid_flags = 0x03U;
        output.valid = true;

        remember_sample(calibrated_accel, calibrated_gyro, accel.timestamp_sample);
        return true;
    }

    /**
     * @brief Processes each high-rate sample and publishes an accumulated control-rate sample.
     *
     * With the default configuration, 1 kHz inputs are integrated individually
     * and emitted as one 4 ms SensorCombined message (approximately 250 Hz).
     * On an invalid input an invalid message is published immediately and both
     * integration windows are reset. The optional flag reports whether this
     * call actually published a control-rate message.
     */
    [[nodiscard]] bool process_and_publish(
        const msg::SensorAccel& accel,
        const msg::SensorGyro& gyro,
        const std::uint64_t now_us,
        middleware::uorb::Topic<msg::SensorCombined>& topic,
        msg::SensorCombined& output,
        bool* const published = nullptr) noexcept
    {
        if (published != nullptr) {
            *published = false;
        }

        const bool input_valid = process(accel, gyro, now_us, output);
        if (!input_valid) {
            reset();
            output.timestamp = now_us;
            output.timestamp_sample = accel.timestamp_sample;
            (void)topic.publish(output);
            return false;
        }

        if (!publish_window_started_) {
            publish_window_started_ = true;
            publish_window_start_sample_us_ = accel.timestamp_sample;
            accumulated_delta_angle_ = {};
            accumulated_delta_velocity_ = {};
            accumulated_dt_s_ = 0.0F;
            if (published != nullptr) {
                *published = false;
            }
            return true;
        }

        accumulated_delta_angle_ += math::Vector3f{
            output.delta_angle_rad[0U],
            output.delta_angle_rad[1U],
            output.delta_angle_rad[2U]};
        accumulated_delta_velocity_ += math::Vector3f{
            output.delta_velocity_m_s[0U],
            output.delta_velocity_m_s[1U],
            output.delta_velocity_m_s[2U]};
        accumulated_dt_s_ += output.gyro_integral_dt_s;

        if (!accumulated_delta_angle_.is_finite() ||
            !accumulated_delta_velocity_.is_finite() ||
            !std::isfinite(accumulated_dt_s_)) {
            reset();
            output = msg::SensorCombined{};
            output.timestamp = now_us;
            output.timestamp_sample = accel.timestamp_sample;
            (void)topic.publish(output);
            return false;
        }

        const std::uint64_t elapsed_us =
            accel.timestamp_sample - publish_window_start_sample_us_;
        if (elapsed_us < config_.publish_interval_us) {
            return true;
        }

        output.timestamp_sample = publish_window_start_sample_us_;
        output.gyro_integral_dt_s = accumulated_dt_s_;
        output.accel_integral_dt_s = accumulated_dt_s_;
        output.delta_angle_rad[0U] = accumulated_delta_angle_.x;
        output.delta_angle_rad[1U] = accumulated_delta_angle_.y;
        output.delta_angle_rad[2U] = accumulated_delta_angle_.z;
        output.delta_velocity_m_s[0U] = accumulated_delta_velocity_.x;
        output.delta_velocity_m_s[1U] = accumulated_delta_velocity_.y;
        output.delta_velocity_m_s[2U] = accumulated_delta_velocity_.z;
        (void)topic.publish(output);

        publish_window_start_sample_us_ = accel.timestamp_sample;
        accumulated_delta_angle_ = {};
        accumulated_delta_velocity_ = {};
        accumulated_dt_s_ = 0.0F;
        if (published != nullptr) {
            *published = true;
        }
        return true;
    }

    void reset() noexcept
    {
        previous_accel_ = {};
        previous_gyro_ = {};
        previous_sample_time_us_ = 0U;
        have_previous_ = false;
        publish_window_start_sample_us_ = 0U;
        accumulated_delta_angle_ = {};
        accumulated_delta_velocity_ = {};
        accumulated_dt_s_ = 0.0F;
        publish_window_started_ = false;
    }

private:
    void remember_sample(
        const math::Vector3f& accel,
        const math::Vector3f& gyro,
        const std::uint64_t sample_time_us) noexcept
    {
        previous_accel_ = accel;
        previous_gyro_ = gyro;
        previous_sample_time_us_ = sample_time_us;
        have_previous_ = true;
    }

    sensor_calibration::AccelerometerCalibration accel_;
    sensor_calibration::GyroscopeCalibration gyro_;
    VehicleIMUConfig config_;
    math::Vector3f previous_accel_{};
    math::Vector3f previous_gyro_{};
    std::uint64_t previous_sample_time_us_{0U};
    bool have_previous_{false};
    std::uint64_t publish_window_start_sample_us_{0U};
    math::Vector3f accumulated_delta_angle_{};
    math::Vector3f accumulated_delta_velocity_{};
    float accumulated_dt_s_{0.0F};
    bool publish_window_started_{false};
};

/**
 * @brief Converts compensated MS5611 pressure to altitude relative to an explicit ground reference.
 *
 * The MS5611 driver already performs PROM/datasheet temperature compensation.
 * SHT30 ambient temperature/humidity are intentionally not inputs to this class.
 */
class VehicleAirData final {
public:
    explicit VehicleAirData(const std::uint64_t max_sample_age_us = 250000U) noexcept
        : max_sample_age_us_(max_sample_age_us)
    {
    }

    [[nodiscard]] bool set_ground_reference(const float pressure_pa) noexcept
    {
        return barometer_.set_reference_pressure(pressure_pa);
    }

    [[nodiscard]] bool set_ground_reference(
        const msg::SensorBaro& sample,
        const std::uint64_t now_us) noexcept
    {
        if (!sample.valid || !std::isfinite(sample.temperature_c) ||
            sample.temperature_c < -40.0F || sample.temperature_c > 85.0F ||
            now_us < sample.timestamp_sample ||
            now_us - sample.timestamp_sample >= max_sample_age_us_) {
            return false;
        }
        return set_ground_reference(sample.pressure_pa);
    }

    [[nodiscard]] bool process(
        const msg::SensorBaro& input,
        const std::uint64_t now_us,
        msg::VehicleAirData& output) const noexcept
    {
        output = msg::VehicleAirData{};
        output.timestamp = now_us;
        output.timestamp_sample = input.timestamp_sample;
        if (max_sample_age_us_ == 0U || !input.valid ||
            now_us < input.timestamp_sample ||
            now_us - input.timestamp_sample >= max_sample_age_us_ ||
            !std::isfinite(input.temperature_c) ||
            input.temperature_c < -40.0F || input.temperature_c > 85.0F) {
            return false;
        }

        float relative_altitude_m = 0.0F;
        if (!barometer_.relative_altitude(input.pressure_pa, relative_altitude_m)) {
            return false;
        }

        output.baro_alt_rel_m = relative_altitude_m;
        output.pressure_pa = input.pressure_pa;
        output.temperature_c = input.temperature_c;
        output.valid = true;
        return true;
    }

    [[nodiscard]] bool process_and_publish(
        const msg::SensorBaro& input,
        const std::uint64_t now_us,
        middleware::uorb::Topic<msg::VehicleAirData>& topic,
        msg::VehicleAirData& output) const noexcept
    {
        const bool valid = process(input, now_us, output);
        (void)topic.publish(output);
        return valid;
    }

private:
    sensor_calibration::BarometerCalibration barometer_;
    std::uint64_t max_sample_age_us_;
};

} // namespace shahbaz::modules::sensors
