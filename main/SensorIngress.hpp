/**
 * @file SensorIngress.hpp
 * @brief Single-queue validation and calibrated sensor message integration.
 */
#pragma once

#include <cstdint>

#include "FlightTopics.hpp"
#include "shahbaz/modules/sensors/Sensors.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::app {

/**
 * @brief Receives driver samples on WorkQueueId::I2c0 and publishes validated topics.
 *
 * Calibration is an explicit boot prerequisite. Until a persisted calibration
 * provider supplies valid IMU coefficients and a ground-pressure reference,
 * derived SensorCombined and VehicleAirData messages remain invalid, preventing
 * Commander from granting Arm.
 */
class SensorIngress final {
public:
    explicit SensorIngress(FlightTopics& topics) noexcept
        : topics_(topics)
    {
    }

    SensorIngress(const SensorIngress&) = delete;
    SensorIngress& operator=(const SensorIngress&) = delete;

    void set_imu_calibrated(const bool calibrated) noexcept
    {
        imu_calibrated_ = calibrated;
        imu_.reset();
    }

    [[nodiscard]] bool set_ground_reference(
        const msg::SensorBaro& sample,
        const std::uint64_t now_us) noexcept
    {
        barometer_reference_valid_ =
            air_data_.set_ground_reference(sample, now_us);
        return barometer_reference_valid_;
    }

    static void imu_callback(
        void* context,
        const msg::SensorAccel& accel_input,
        const msg::SensorGyro& gyro_input,
        const float /*temperature_c*/) noexcept
    {
        if (context == nullptr) return;
        auto& self = *static_cast<SensorIngress*>(context);
        const std::uint64_t now = platform::hrt_absolute_time();
        msg::SensorAccel accel = accel_input;
        msg::SensorGyro gyro = gyro_input;
        const bool accel_valid =
            self.validators_.validate_and_publish(accel, now, self.topics_.sensor_accel);
        const bool gyro_valid =
            self.validators_.validate_and_publish(gyro, now, self.topics_.sensor_gyro);

        if (!self.imu_calibrated_ || !accel_valid || !gyro_valid) {
            msg::SensorCombined invalid{};
            invalid.timestamp = now;
            invalid.timestamp_sample = accel.timestamp_sample;
            (void)self.topics_.sensor_combined.publish(invalid);
            return;
        }

        msg::SensorCombined combined{};
        (void)self.imu_.process_and_publish(
            accel, gyro, now, self.topics_.sensor_combined, combined);
    }

    static void barometer_callback(
        void* context, const msg::SensorBaro& input) noexcept
    {
        if (context == nullptr) return;
        auto& self = *static_cast<SensorIngress*>(context);
        const std::uint64_t now = platform::hrt_absolute_time();
        msg::SensorBaro sample = input;
        const bool valid =
            self.validators_.validate_and_publish(sample, now, self.topics_.sensor_baro);

        msg::VehicleAirData output{};
        if (!valid || !self.barometer_reference_valid_) {
            output.timestamp = now;
            output.timestamp_sample = sample.timestamp_sample;
            (void)self.topics_.vehicle_air_data.publish(output);
            return;
        }
        (void)self.air_data_.process_and_publish(
            sample, now, self.topics_.vehicle_air_data, output);
    }

    static void distance_callback(
        void* context, const msg::DistanceSensor& input) noexcept
    {
        if (context == nullptr) return;
        auto& self = *static_cast<SensorIngress*>(context);
        msg::DistanceSensor sample = input;
        (void)self.validators_.validate_and_publish(
            sample, platform::hrt_absolute_time(), self.topics_.distance_sensor);
    }

    static void hygrometer_callback(
        void* context, const msg::SensorHygrometer& input) noexcept
    {
        if (context == nullptr) return;
        auto& self = *static_cast<SensorIngress*>(context);
        msg::SensorHygrometer sample = input;
        (void)self.validators_.validate_and_publish(
            sample, platform::hrt_absolute_time(), self.topics_.sensor_hygrometer);
    }

    void poll(const std::uint64_t now_us) noexcept
    {
        const auto health = validators_.poll_and_publish(
            now_us,
            topics_.sensor_accel,
            topics_.sensor_gyro,
            topics_.sensor_baro,
            topics_.distance_sensor,
            topics_.sensor_hygrometer);

        if (!health.imu_valid() || !imu_calibrated_) {
            msg::SensorCombined invalid{};
            invalid.timestamp = now_us;
            invalid.timestamp_sample = now_us;
            (void)topics_.sensor_combined.publish(invalid);
        }

        if (!health.baro_valid || !barometer_reference_valid_) {
            msg::VehicleAirData invalid{};
            invalid.timestamp = now_us;
            invalid.timestamp_sample = now_us;
            (void)topics_.vehicle_air_data.publish(invalid);
        }
    }

    [[nodiscard]] bool imu_calibrated() const noexcept { return imu_calibrated_; }
    [[nodiscard]] bool barometer_reference_valid() const noexcept
    {
        return barometer_reference_valid_;
    }

private:
    FlightTopics& topics_;
    modules::sensors::SensorValidators validators_{};
    modules::sensors::VehicleIMU imu_{};
    modules::sensors::VehicleAirData air_data_{};
    bool imu_calibrated_{false};
    bool barometer_reference_valid_{false};
};

} // namespace shahbaz::app
