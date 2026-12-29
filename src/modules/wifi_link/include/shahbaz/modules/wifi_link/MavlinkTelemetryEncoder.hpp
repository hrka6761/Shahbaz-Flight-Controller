/**
 * @file MavlinkTelemetryEncoder.hpp
 * @brief Encode Shahbaz telemetry using the upstream MAVLink common dialect.
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

#include "common/mavlink.h"
#include "messages.hpp"

namespace shahbaz::modules::wifi_link {

struct MavlinkIdentity final {
    std::uint8_t system_id{1U};
    std::uint8_t component_id{MAV_COMP_ID_AUTOPILOT1};

    [[nodiscard]] bool valid() const noexcept
    {
        return system_id != 0U && component_id != 0U;
    }
};

/**
 * @brief Stateless, allocation-free mapping from internal topics to MAVLink.
 *
 * Invalid source samples are omitted rather than encoded as live measurements.
 * Fields without a corresponding Shahbaz source are marked with MAVLink's
 * floating-point NaN invalid value, or the message-specific integer sentinel.
 */
class MavlinkTelemetryEncoder final {
public:
    [[nodiscard]] static bool heartbeat(
        const msg::VehicleStatus& input,
        const MavlinkIdentity& identity,
        mavlink_message_t& output) noexcept
    {
        output = mavlink_message_t{};
        if (!identity.valid() || !input.valid) {
            return false;
        }

        const bool armed = input.arming_state == msg::ArmingState::Armed;
        const std::uint8_t base_mode = armed
            ? static_cast<std::uint8_t>(MAV_MODE_FLAG_SAFETY_ARMED)
            : std::uint8_t{0U};
        const std::uint8_t state = input.failsafe
            ? MAV_STATE_CRITICAL
            : (armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);

        (void)mavlink_msg_heartbeat_pack(
            identity.system_id, identity.component_id, &output,
            MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC,
            base_mode, 0U, state);
        return true;
    }

    [[nodiscard]] static bool highres_imu(
        const msg::SensorCombined& input,
        const MavlinkIdentity& identity,
        mavlink_message_t& output) noexcept
    {
        output = mavlink_message_t{};
        if (!identity.valid() || !input.valid ||
            input.timestamp_sample == 0U) {
            return false;
        }

        const bool gyro_valid = (input.valid_flags & 0x01U) != 0U &&
                                finite3(input.gyro_rad);
        const bool accel_valid = (input.valid_flags & 0x02U) != 0U &&
                                 finite3(input.accel_m_s2);
        if (!gyro_valid && !accel_valid) {
            return false;
        }

        const float nan = std::numeric_limits<float>::quiet_NaN();
        const float ax = accel_valid ? input.accel_m_s2[0U] : nan;
        const float ay = accel_valid ? input.accel_m_s2[1U] : nan;
        const float az = accel_valid ? input.accel_m_s2[2U] : nan;
        const float gx = gyro_valid ? input.gyro_rad[0U] : nan;
        const float gy = gyro_valid ? input.gyro_rad[1U] : nan;
        const float gz = gyro_valid ? input.gyro_rad[2U] : nan;

        std::uint16_t fields_updated = 0U;
        if (accel_valid) {
            fields_updated = static_cast<std::uint16_t>(
                fields_updated | HIGHRES_IMU_UPDATED_XACC |
                HIGHRES_IMU_UPDATED_YACC | HIGHRES_IMU_UPDATED_ZACC);
        }
        if (gyro_valid) {
            fields_updated = static_cast<std::uint16_t>(
                fields_updated | HIGHRES_IMU_UPDATED_XGYRO |
                HIGHRES_IMU_UPDATED_YGYRO | HIGHRES_IMU_UPDATED_ZGYRO);
        }

        (void)mavlink_msg_highres_imu_pack(
            identity.system_id, identity.component_id, &output,
            input.timestamp_sample,
            ax, ay, az, gx, gy, gz,
            nan, nan, nan, nan, nan, nan, nan,
            fields_updated, 0U);
        return true;
    }

    [[nodiscard]] static bool scaled_pressure(
        const msg::SensorBaro& input,
        const MavlinkIdentity& identity,
        mavlink_message_t& output) noexcept
    {
        output = mavlink_message_t{};
        if (!identity.valid() || !input.valid ||
            input.timestamp_sample == 0U ||
            !std::isfinite(input.pressure_pa) || input.pressure_pa <= 0.0F ||
            !std::isfinite(input.temperature_c)) {
            return false;
        }

        const float temperature_centi = input.temperature_c * 100.0F;
        if (temperature_centi <
                static_cast<float>(std::numeric_limits<std::int16_t>::min()) ||
            temperature_centi >
                static_cast<float>(std::numeric_limits<std::int16_t>::max())) {
            return false;
        }

        const auto temperature = static_cast<std::int16_t>(
            std::lround(temperature_centi));
        (void)mavlink_msg_scaled_pressure_pack(
            identity.system_id, identity.component_id, &output,
            boot_time_ms(input.timestamp_sample),
            input.pressure_pa / 100.0F,
            std::numeric_limits<float>::quiet_NaN(),
            temperature, INT16_MAX);
        return true;
    }

    [[nodiscard]] static bool altitude(
        const msg::VehicleAirData& input,
        const MavlinkIdentity& identity,
        mavlink_message_t& output) noexcept
    {
        output = mavlink_message_t{};
        if (!identity.valid() || !input.valid ||
            input.timestamp_sample == 0U ||
            !std::isfinite(input.baro_alt_rel_m)) {
            return false;
        }

        const float nan = std::numeric_limits<float>::quiet_NaN();
        (void)mavlink_msg_altitude_pack(
            identity.system_id, identity.component_id, &output,
            input.timestamp_sample, nan, nan, nan,
            input.baro_alt_rel_m, nan, nan);
        return true;
    }

    [[nodiscard]] static bool distance_sensor(
        const msg::DistanceSensor& input,
        const MavlinkIdentity& identity,
        mavlink_message_t& output) noexcept
    {
        output = mavlink_message_t{};
        if (!identity.valid() || !input.valid ||
            input.timestamp_sample == 0U || input.range_status != 0U ||
            !std::isfinite(input.min_distance_m) ||
            !std::isfinite(input.max_distance_m) ||
            !std::isfinite(input.current_distance_m) ||
            input.min_distance_m < 0.0F ||
            input.max_distance_m <= input.min_distance_m ||
            input.current_distance_m < input.min_distance_m ||
            input.current_distance_m > input.max_distance_m ||
            input.signal_quality > 100U) {
            return false;
        }

        const float min_cm = input.min_distance_m * 100.0F;
        const float max_cm = input.max_distance_m * 100.0F;
        const float current_cm = input.current_distance_m * 100.0F;
        constexpr float kMaxCentimeters =
            static_cast<float>(std::numeric_limits<std::uint16_t>::max());
        if (max_cm > kMaxCentimeters) {
            return false;
        }

        const auto min_distance = static_cast<std::uint16_t>(std::lround(min_cm));
        const auto max_distance = static_cast<std::uint16_t>(std::lround(max_cm));
        const auto current_distance =
            static_cast<std::uint16_t>(std::lround(current_cm));
        if (max_distance <= min_distance ||
            current_distance < min_distance ||
            current_distance > max_distance) {
            return false;
        }

        const float quaternion[4U]{0.0F, 0.0F, 0.0F, 0.0F};
        (void)mavlink_msg_distance_sensor_pack(
            identity.system_id, identity.component_id, &output,
            boot_time_ms(input.timestamp_sample),
            min_distance, max_distance, current_distance,
            MAV_DISTANCE_SENSOR_LASER, 0U,
            MAV_SENSOR_ROTATION_PITCH_270, UINT8_MAX,
            0.0F, 0.0F, quaternion, input.signal_quality);
        return true;
    }

    [[nodiscard]] static bool hygrometer(
        const msg::SensorHygrometer& input,
        const MavlinkIdentity& identity,
        mavlink_message_t& output) noexcept
    {
        output = mavlink_message_t{};
        if (!identity.valid() || !input.valid ||
            input.timestamp_sample == 0U ||
            !std::isfinite(input.temperature_c) ||
            !std::isfinite(input.humidity_rh) ||
            input.humidity_rh < 0.0F || input.humidity_rh > 100.0F) {
            return false;
        }

        const float temperature_centi = input.temperature_c * 100.0F;
        const float humidity_centi = input.humidity_rh * 100.0F;
        if (temperature_centi <
                static_cast<float>(std::numeric_limits<std::int16_t>::min()) ||
            temperature_centi >
                static_cast<float>(std::numeric_limits<std::int16_t>::max())) {
            return false;
        }

        const auto temperature = static_cast<std::int16_t>(
            std::lround(temperature_centi));
        const auto humidity = static_cast<std::uint16_t>(
            std::lround(humidity_centi));
        (void)mavlink_msg_hygrometer_sensor_pack(
            identity.system_id, identity.component_id, &output,
            0U, temperature, humidity);
        return true;
    }

    [[nodiscard]] static bool wifi_rssi(
        const msg::LinkStatus& input,
        const std::uint32_t time_boot_ms_value,
        const MavlinkIdentity& identity,
        mavlink_message_t& output) noexcept
    {
        output = mavlink_message_t{};
        if (!identity.valid() || !input.valid || !input.connected ||
            input.signal_quality == msg::SignalQuality::Unknown ||
            input.rssi_dbm < -127 || input.rssi_dbm > 0) {
            return false;
        }

        const char name[10U] = {'W', 'I', 'F', 'I', '_',
                                'R', 'S', 'S', 'I', '\0'};
        (void)mavlink_msg_named_value_float_pack(
            identity.system_id, identity.component_id, &output,
            time_boot_ms_value, name, static_cast<float>(input.rssi_dbm));
        return true;
    }

    [[nodiscard]] static constexpr std::uint32_t boot_time_ms(
        const std::uint64_t time_us) noexcept
    {
        return static_cast<std::uint32_t>(time_us / 1000U);
    }

private:
    [[nodiscard]] static bool finite3(const float values[3U]) noexcept
    {
        return std::isfinite(values[0U]) &&
               std::isfinite(values[1U]) &&
               std::isfinite(values[2U]);
    }
};

} // namespace shahbaz::modules::wifi_link
