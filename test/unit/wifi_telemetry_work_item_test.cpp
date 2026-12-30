/**
 * @file wifi_telemetry_work_item_test.cpp
 * @brief Host tests for bounded runtime MAVLink telemetry scheduling.
 */
#include <array>
#include <cstddef>
#include <cstdint>

#include "gtest/gtest.h"
#include "FlightTopics.hpp"
#include "WifiTelemetryWorkItem.hpp"
#include "fake_platform.hpp"

namespace {
using namespace shahbaz;
using app::FlightTopics;
using app::WifiTelemetryWorkItem;
using middleware::work_queue::WorkQueue;
using middleware::work_queue::WorkQueueStatus;
using test::FakeClock;
using test::HostMutex;

std::uint64_t clock_now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

struct TelemetryCapture final {
    std::array<mavlink_message_t, 16U> messages{};
    std::size_t count{0U};
    bool accept{true};
};

bool capture_message(void* context, const mavlink_message_t& message) noexcept
{
    auto* capture = static_cast<TelemetryCapture*>(context);
    if (capture == nullptr || !capture->accept ||
        capture->count >= capture->messages.size()) {
        return false;
    }
    capture->messages[capture->count++] = message;
    return true;
}

bool contains_message(
    const TelemetryCapture& capture, const std::uint32_t message_id) noexcept
{
    for (std::size_t i = 0U; i < capture.count; ++i) {
        if (capture.messages[i].msgid == message_id) {
            return true;
        }
    }
    return false;
}

msg::SensorCombined make_imu(const std::uint64_t timestamp)
{
    msg::SensorCombined imu{};
    imu.timestamp = timestamp;
    imu.timestamp_sample = timestamp;
    imu.gyro_rad[0U] = 0.1F;
    imu.gyro_rad[1U] = -0.2F;
    imu.gyro_rad[2U] = 0.3F;
    imu.accel_m_s2[0U] = 0.0F;
    imu.accel_m_s2[1U] = 0.0F;
    imu.accel_m_s2[2U] = -9.80665F;
    imu.valid_flags = 0x03U;
    imu.valid = true;
    return imu;
}

TEST(WifiTelemetryWorkItem, SendsFreshHeartbeatAndFlightTimeAndStopsCleanly)
{
    FakeClock clock;
    clock.advance_us(1000000U);
    HostMutex queue_mutex;
    HostMutex topic_mutex;
    HostMutex callback_mutex;
    HostMutex state_mutex;
    WorkQueue queue(queue_mutex);
    FlightTopics topics(topic_mutex, callback_mutex);
    TelemetryCapture capture{};

    WifiTelemetryWorkItem telemetry(
        queue, &clock_now, &clock, state_mutex, topics,
        &capture_message, &capture);
    ASSERT_EQ(telemetry.start(), WorkQueueStatus::Ok);

    msg::VehicleStatus status{};
    status.timestamp = clock.now();
    status.timestamp_sample = clock.now();
    status.flight_time_ms = 123U;
    status.valid = true;
    ASSERT_NE(topics.vehicle_status.publish(status), 0U);

    clock.advance_us(WifiTelemetryWorkItem::kRunIntervalUs);
    ASSERT_TRUE(queue.run_one(clock.now()));

    EXPECT_TRUE(contains_message(capture, MAVLINK_MSG_ID_HEARTBEAT));
    EXPECT_TRUE(contains_message(capture, MAVLINK_MSG_ID_NAMED_VALUE_INT));
    EXPECT_EQ(telemetry.dropped_message_count(), 0U);

    ASSERT_EQ(telemetry.stop(), WorkQueueStatus::Ok);
    const std::size_t count_after_stop = capture.count;
    clock.advance_us(WifiTelemetryWorkItem::kRunIntervalUs * 2U);
    EXPECT_FALSE(queue.run_one(clock.now()));
    EXPECT_EQ(capture.count, count_after_stop);
}

TEST(WifiTelemetryWorkItem, DoesNotEncodeStaleImuSamples)
{
    FakeClock clock;
    clock.advance_us(1000000U);
    HostMutex queue_mutex;
    HostMutex topic_mutex;
    HostMutex callback_mutex;
    HostMutex state_mutex;
    WorkQueue queue(queue_mutex);
    FlightTopics topics(topic_mutex, callback_mutex);
    TelemetryCapture capture{};

    WifiTelemetryWorkItem telemetry(
        queue, &clock_now, &clock, state_mutex, topics,
        &capture_message, &capture);
    ASSERT_EQ(telemetry.start(), WorkQueueStatus::Ok);
    ASSERT_NE(topics.sensor_combined.publish(make_imu(clock.now())), 0U);

    clock.advance_us(15000U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(contains_message(capture, MAVLINK_MSG_ID_HIGHRES_IMU));
    EXPECT_EQ(telemetry.dropped_message_count(), 0U);
    EXPECT_EQ(telemetry.stop(), WorkQueueStatus::Ok);
}

TEST(WifiTelemetryWorkItem, CountsBoundedTransportQueueDrops)
{
    FakeClock clock;
    clock.advance_us(1000000U);
    HostMutex queue_mutex;
    HostMutex topic_mutex;
    HostMutex callback_mutex;
    HostMutex state_mutex;
    WorkQueue queue(queue_mutex);
    FlightTopics topics(topic_mutex, callback_mutex);
    TelemetryCapture capture{};
    capture.accept = false;

    WifiTelemetryWorkItem telemetry(
        queue, &clock_now, &clock, state_mutex, topics,
        &capture_message, &capture);
    ASSERT_EQ(telemetry.start(), WorkQueueStatus::Ok);
    ASSERT_NE(topics.sensor_combined.publish(make_imu(clock.now())), 0U);

    clock.advance_us(WifiTelemetryWorkItem::kRunIntervalUs);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_GT(telemetry.dropped_message_count(), 0U);
    EXPECT_EQ(telemetry.stop(), WorkQueueStatus::Ok);
}

TEST(WifiTelemetryWorkItem, RejectsInvalidConfiguration)
{
    FakeClock clock;
    HostMutex queue_mutex;
    HostMutex topic_mutex;
    HostMutex callback_mutex;
    HostMutex state_mutex;
    WorkQueue queue(queue_mutex);
    FlightTopics topics(topic_mutex, callback_mutex);

    WifiTelemetryWorkItem telemetry(
        queue, nullptr, &clock, state_mutex, topics,
        &capture_message, nullptr);
    EXPECT_FALSE(telemetry.ready());
    EXPECT_EQ(telemetry.start(), WorkQueueStatus::InvalidArgument);
}

} // namespace
