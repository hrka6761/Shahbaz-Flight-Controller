#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "common/mavlink.h"
#include "shahbaz/modules/wifi_link/MavlinkTelemetryEncoder.hpp"

namespace {

using shahbaz::modules::wifi_link::MavlinkIdentity;
using shahbaz::modules::wifi_link::MavlinkTelemetryEncoder;

TEST(MavlinkTelemetryEncoder, MapsHeartbeatArmingAndFailsafeState)
{
    shahbaz::msg::VehicleStatus status{};
    status.valid = true;
    status.timestamp_sample = 1000000U;
    status.arming_state = shahbaz::msg::ArmingState::Armed;
    status.failsafe = false;

    mavlink_message_t message{};
    ASSERT_TRUE(MavlinkTelemetryEncoder::heartbeat(
        status, 1100000U, MavlinkIdentity{}, message));

    mavlink_heartbeat_t decoded{};
    mavlink_msg_heartbeat_decode(&message, &decoded);
    EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(decoded.type, MAV_TYPE_QUADROTOR);
    EXPECT_EQ(decoded.autopilot, MAV_AUTOPILOT_GENERIC);
    EXPECT_NE((decoded.base_mode & MAV_MODE_FLAG_SAFETY_ARMED), 0U);
    EXPECT_EQ(decoded.system_status, MAV_STATE_ACTIVE);

    status.failsafe = true;
    ASSERT_TRUE(MavlinkTelemetryEncoder::heartbeat(
        status, 1100000U, MavlinkIdentity{}, message));
    mavlink_msg_heartbeat_decode(&message, &decoded);
    EXPECT_EQ(decoded.system_status, MAV_STATE_CRITICAL);
}

TEST(MavlinkTelemetryEncoder, MapsHighresImuAxesAndUpdatedFields)
{
    shahbaz::msg::SensorCombined sensor{};
    sensor.valid = true;
    sensor.valid_flags = 0x03U;
    sensor.timestamp_sample = 1250000U;
    sensor.accel_m_s2[0U] = 1.0F;
    sensor.accel_m_s2[1U] = 2.0F;
    sensor.accel_m_s2[2U] = -9.81F;
    sensor.gyro_rad[0U] = 0.1F;
    sensor.gyro_rad[1U] = -0.2F;
    sensor.gyro_rad[2U] = 0.3F;

    mavlink_message_t message{};
    ASSERT_TRUE(MavlinkTelemetryEncoder::highres_imu(
        sensor, 1251000U, MavlinkIdentity{}, message));
    mavlink_highres_imu_t decoded{};
    mavlink_msg_highres_imu_decode(&message, &decoded);

    EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_HIGHRES_IMU);
    EXPECT_EQ(decoded.time_usec, 1250000U);
    EXPECT_FLOAT_EQ(decoded.xacc, 1.0F);
    EXPECT_FLOAT_EQ(decoded.yacc, 2.0F);
    EXPECT_FLOAT_EQ(decoded.zacc, -9.81F);
    EXPECT_FLOAT_EQ(decoded.xgyro, 0.1F);
    EXPECT_FLOAT_EQ(decoded.ygyro, -0.2F);
    EXPECT_FLOAT_EQ(decoded.zgyro, 0.3F);
    EXPECT_TRUE((decoded.fields_updated & HIGHRES_IMU_UPDATED_XACC) != 0U);
    EXPECT_TRUE((decoded.fields_updated & HIGHRES_IMU_UPDATED_ZGYRO) != 0U);
    EXPECT_TRUE(std::isnan(decoded.xmag));
}

TEST(MavlinkTelemetryEncoder, PreservesPartialImuValidity)
{
    shahbaz::msg::SensorCombined sensor{};
    sensor.valid = true;
    sensor.valid_flags = 0x01U;
    sensor.timestamp_sample = 2000U;
    sensor.gyro_rad[0U] = 1.0F;
    sensor.gyro_rad[1U] = 2.0F;
    sensor.gyro_rad[2U] = 3.0F;

    mavlink_message_t message{};
    ASSERT_TRUE(MavlinkTelemetryEncoder::highres_imu(
        sensor, 1251000U, MavlinkIdentity{}, message));
    mavlink_highres_imu_t decoded{};
    mavlink_msg_highres_imu_decode(&message, &decoded);

    EXPECT_TRUE(std::isnan(decoded.xacc));
    EXPECT_FALSE((decoded.fields_updated & HIGHRES_IMU_UPDATED_XACC) != 0U);
    EXPECT_TRUE((decoded.fields_updated & HIGHRES_IMU_UPDATED_XGYRO) != 0U);
}

TEST(MavlinkTelemetryEncoder, ConvertsPressureToHectopascalsAndTemperatureToCentiC)
{
    shahbaz::msg::SensorBaro baro{};
    baro.valid = true;
    baro.timestamp_sample = 1000000U;
    baro.pressure_pa = 101325.0F;
    baro.temperature_c = 25.5F;

    mavlink_message_t message{};
    ASSERT_TRUE(MavlinkTelemetryEncoder::scaled_pressure(
        baro, 1001000U, MavlinkIdentity{}, message));
    mavlink_scaled_pressure_t decoded{};
    mavlink_msg_scaled_pressure_decode(&message, &decoded);

    EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_SCALED_PRESSURE);
    EXPECT_EQ(decoded.time_boot_ms, 1000U);
    EXPECT_NEAR(decoded.press_abs, 1013.25F, 0.01F);
    EXPECT_TRUE(std::isnan(decoded.press_diff));
    EXPECT_EQ(decoded.temperature, 2550);
    EXPECT_EQ(decoded.temperature_press_diff, INT16_MAX);
}

TEST(MavlinkTelemetryEncoder, MarksUnavailableAltitudeFieldsAsNan)
{
    shahbaz::msg::VehicleAirData air{};
    air.valid = true;
    air.timestamp_sample = 9000000U;
    air.baro_alt_rel_m = 3.25F;

    mavlink_message_t message{};
    ASSERT_TRUE(MavlinkTelemetryEncoder::altitude(
        air, 9001000U, MavlinkIdentity{}, message));
    mavlink_altitude_t decoded{};
    mavlink_msg_altitude_decode(&message, &decoded);

    EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_ALTITUDE);
    EXPECT_FLOAT_EQ(decoded.altitude_relative, 3.25F);
    EXPECT_TRUE(std::isnan(decoded.altitude_amsl));
    EXPECT_TRUE(std::isnan(decoded.bottom_clearance));
}

TEST(MavlinkTelemetryEncoder, MapsDownwardRangeToDistanceSensorCentimeters)
{
    shahbaz::msg::DistanceSensor range{};
    range.valid = true;
    range.timestamp_sample = 3456000U;
    range.min_distance_m = 0.05F;
    range.max_distance_m = 4.0F;
    range.current_distance_m = 1.23F;
    range.range_status = 0U;
    range.signal_quality = 70U;

    mavlink_message_t message{};
    ASSERT_TRUE(MavlinkTelemetryEncoder::distance_sensor(
        range, 3457000U, MavlinkIdentity{}, message));
    mavlink_distance_sensor_t decoded{};
    mavlink_msg_distance_sensor_decode(&message, &decoded);

    EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_DISTANCE_SENSOR);
    EXPECT_EQ(decoded.time_boot_ms, 3456U);
    EXPECT_EQ(decoded.min_distance, 5U);
    EXPECT_EQ(decoded.max_distance, 400U);
    EXPECT_EQ(decoded.current_distance, 123U);
    EXPECT_EQ(decoded.type, MAV_DISTANCE_SENSOR_LASER);
    EXPECT_EQ(decoded.orientation, MAV_SENSOR_ROTATION_PITCH_270);
    EXPECT_EQ(decoded.signal_quality, 70U);

    range.range_status = 1U;
    EXPECT_FALSE(MavlinkTelemetryEncoder::distance_sensor(
        range, 3457000U, MavlinkIdentity{}, message));
}

TEST(MavlinkTelemetryEncoder, MapsHygrometerCentiUnits)
{
    shahbaz::msg::SensorHygrometer sensor{};
    sensor.valid = true;
    sensor.timestamp_sample = 100U;
    sensor.temperature_c = 22.35F;
    sensor.humidity_rh = 55.67F;

    mavlink_message_t message{};
    ASSERT_TRUE(MavlinkTelemetryEncoder::hygrometer(
        sensor, 1000U, MavlinkIdentity{}, message));
    mavlink_hygrometer_sensor_t decoded{};
    mavlink_msg_hygrometer_sensor_decode(&message, &decoded);

    EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_HYGROMETER_SENSOR);
    EXPECT_EQ(decoded.temperature, 2235);
    EXPECT_EQ(decoded.humidity, 5567U);
}

TEST(MavlinkTelemetryEncoder, EncodesValidWifiRssiAsNamedValue)
{
    shahbaz::msg::LinkStatus link{};
    link.valid = true;
    link.connected = true;
    link.heartbeat_valid = true;
    link.timestamp = 1235000U;
    link.rssi_timestamp_sample = 1235000U;
    link.rssi_dbm = -53;
    link.signal_quality = shahbaz::msg::SignalQuality::Good;

    mavlink_message_t message{};
    ASSERT_TRUE(MavlinkTelemetryEncoder::wifi_rssi(
        link, 1235000U, MavlinkIdentity{}, message));
    mavlink_named_value_float_t decoded{};
    mavlink_msg_named_value_float_decode(&message, &decoded);

    EXPECT_EQ(message.msgid, MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    EXPECT_STREQ(decoded.name, "WIFI_RSSI");
    EXPECT_FLOAT_EQ(decoded.value, -53.0F);

    link.signal_quality = shahbaz::msg::SignalQuality::Unknown;
    EXPECT_FALSE(MavlinkTelemetryEncoder::wifi_rssi(
        link, 1235000U, MavlinkIdentity{}, message));
}

TEST(MavlinkTelemetryEncoder, RejectsInvalidSourceSamplesAndIdentity)
{
    shahbaz::msg::SensorBaro baro{};
    baro.valid = true;
    baro.timestamp_sample = 1000U;
    baro.pressure_pa = 101000.0F;
    baro.temperature_c = 20.0F;
    mavlink_message_t message{};

    EXPECT_FALSE(MavlinkTelemetryEncoder::scaled_pressure(
        baro, 1001000U, MavlinkIdentity{0U, MAV_COMP_ID_AUTOPILOT1}, message));
    EXPECT_FALSE(MavlinkTelemetryEncoder::scaled_pressure(
        baro, 1001000U, MavlinkIdentity{}, message));
    baro.valid = false;
    EXPECT_FALSE(MavlinkTelemetryEncoder::scaled_pressure(
        baro, 1001000U, MavlinkIdentity{}, message));
}

} // namespace


TEST(MavlinkTelemetryEncoder, RejectsStaleAndFutureSensorSamples)
{
    shahbaz::modules::wifi_link::TelemetryFreshnessConfig freshness{};
    shahbaz::msg::SensorBaro baro{};
    baro.valid = true;
    baro.timestamp_sample = 1000000U;
    baro.pressure_pa = 101325.0F;
    baro.temperature_c = 20.0F;
    mavlink_message_t message{};

    EXPECT_TRUE(MavlinkTelemetryEncoder::scaled_pressure(
        baro, 1020000U, MavlinkIdentity{}, message, freshness));
    EXPECT_FALSE(MavlinkTelemetryEncoder::scaled_pressure(
        baro, 1020001U, MavlinkIdentity{}, message, freshness));
    EXPECT_FALSE(MavlinkTelemetryEncoder::scaled_pressure(
        baro, 999999U, MavlinkIdentity{}, message, freshness));

    shahbaz::msg::DistanceSensor range{};
    range.valid = true;
    range.timestamp_sample = 1000000U;
    range.min_distance_m = 0.05F;
    range.max_distance_m = 4.0F;
    range.current_distance_m = 1.0F;
    range.range_status = 0U;
    range.signal_quality = 80U;
    EXPECT_TRUE(MavlinkTelemetryEncoder::distance_sensor(
        range, 1100000U, MavlinkIdentity{}, message, freshness));
    EXPECT_FALSE(MavlinkTelemetryEncoder::distance_sensor(
        range, 1100001U, MavlinkIdentity{}, message, freshness));
}

TEST(MavlinkTelemetryEncoder, RejectsStaleLinkAndDoesNotPublishOldRssi)
{
    shahbaz::msg::LinkStatus link{};
    link.valid = true;
    link.connected = true;
    link.heartbeat_valid = true;
    link.timestamp = 1000000U;
    link.rssi_timestamp_sample = 1000000U;
    link.rssi_dbm = -60;
    link.signal_quality = shahbaz::msg::SignalQuality::Weak;
    mavlink_message_t message{};

    EXPECT_TRUE(MavlinkTelemetryEncoder::wifi_rssi(
        link, 1250000U, MavlinkIdentity{}, message));
    EXPECT_FALSE(MavlinkTelemetryEncoder::wifi_rssi(
        link, 1250001U, MavlinkIdentity{}, message));
    EXPECT_FALSE(MavlinkTelemetryEncoder::wifi_rssi(
        link, 999999U, MavlinkIdentity{}, message));
}

TEST(MavlinkTelemetryEncoder, EncodesFlightTimeAndThreeLevelWifiQuality)
{
    shahbaz::msg::VehicleStatus status{};
    status.valid = true;
    status.timestamp_sample = 1000000U;
    status.flight_time_ms = 54321U;
    mavlink_message_t message{};

    ASSERT_TRUE(MavlinkTelemetryEncoder::flight_time(
        status, 1100000U, MavlinkIdentity{}, message));
    mavlink_named_value_int_t flight{};
    mavlink_msg_named_value_int_decode(&message, &flight);
    EXPECT_STREQ(flight.name, "FLIGHT_MS");
    EXPECT_EQ(flight.value, 54321);

    shahbaz::msg::LinkStatus link{};
    link.valid = true;
    link.connected = true;
    link.heartbeat_valid = true;
    link.timestamp = 2000000U;
    link.rssi_timestamp_sample = 2000000U;
    link.signal_quality = shahbaz::msg::SignalQuality::Critical;

    ASSERT_TRUE(MavlinkTelemetryEncoder::wifi_quality(
        link, 2100000U, MavlinkIdentity{}, message));
    mavlink_named_value_int_t quality{};
    mavlink_msg_named_value_int_decode(&message, &quality);
    EXPECT_STREQ(quality.name, "WIFI_QUAL");
    EXPECT_EQ(quality.value, 3);
}
