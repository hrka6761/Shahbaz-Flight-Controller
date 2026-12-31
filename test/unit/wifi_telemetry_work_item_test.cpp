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
#include "WifiLinkTopicBridge.hpp"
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

struct PeerTelemetryCapture final {
    std::array<std::uint32_t, 16U> peer_ids{};
    std::array<std::uint32_t, 16U> message_ids{};
    std::size_t count{0U};
    std::size_t attempt_count{0U};
    std::size_t fail_next_count{0U};
};

bool capture_peer_telemetry(
    void* context, const std::uint32_t peer_id,
    const mavlink_message_t& message) noexcept
{
    auto* capture = static_cast<PeerTelemetryCapture*>(context);
    if (capture == nullptr) {
        return false;
    }
    ++capture->attempt_count;
    if (capture->fail_next_count > 0U) {
        --capture->fail_next_count;
        return false;
    }
    if (capture->count >= capture->peer_ids.size()) {
        return false;
    }
    capture->peer_ids[capture->count] = peer_id;
    capture->message_ids[capture->count] = message.msgid;
    ++capture->count;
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

TEST(WifiLinkTopicBridge, ObserverCannotMaskOwnerAndRssiIsPeerScoped)
{
    HostMutex topic_mutex;
    HostMutex callback_mutex;
    FlightTopics topics(topic_mutex, callback_mutex);
    PeerTelemetryCapture telemetry_capture{};
    app::WifiLinkTopicBridge bridge(
        topics, &capture_peer_telemetry, &telemetry_capture);
    middleware::uorb::Subscription<msg::LinkStatus> subscription(topics.link_status);

    msg::LinkStatus owner{};
    owner.timestamp = 1000000U;
    owner.timestamp_sample = 1000000U;
    owner.rssi_timestamp_sample = 995000U;
    owner.rssi_dbm = -47;
    owner.signal_quality = msg::SignalQuality::Good;
    owner.active_client_id = 11U;
    owner.connected = true;
    owner.heartbeat_valid = true;
    owner.valid = true;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 11U, owner);

    msg::LinkStatus observed{};
    ASSERT_TRUE(subscription.update(observed));
    EXPECT_TRUE(observed.connected);
    EXPECT_EQ(observed.active_client_id, 11U);
    ASSERT_EQ(telemetry_capture.count, 2U);
    EXPECT_EQ(telemetry_capture.peer_ids[0U], 11U);
    EXPECT_EQ(telemetry_capture.peer_ids[1U], 11U);
    EXPECT_TRUE(telemetry_capture.message_ids[0U] == MAVLINK_MSG_ID_NAMED_VALUE_INT ||
                telemetry_capture.message_ids[1U] == MAVLINK_MSG_ID_NAMED_VALUE_INT);
    EXPECT_TRUE(telemetry_capture.message_ids[0U] == MAVLINK_MSG_ID_NAMED_VALUE_FLOAT ||
                telemetry_capture.message_ids[1U] == MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);

    // Observer telemetry is routed only to peer 22. Its heartbeat must not
    // refresh the shared controller LinkStatus owned by peer 11.
    msg::LinkStatus observer = owner;
    observer.timestamp = 1010000U;
    observer.timestamp_sample = 1010000U;
    observer.rssi_timestamp_sample = 1005000U;
    observer.rssi_dbm = -63;
    // The real WifiLink status for an observer has no active control owner.
    observer.active_client_id = 0U;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 22U, observer);
    EXPECT_FALSE(subscription.update(observed));

    // WifiLink publishes status more frequently than the RSSI measurement
    // changes. The same sample must not fill the DTLS queue repeatedly.
    observer.timestamp = 1020000U;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 22U, observer);
    EXPECT_EQ(telemetry_capture.count, 4U);
    observer.timestamp = 1110000U;
    observer.rssi_timestamp_sample = 1105000U;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 22U, observer);
    ASSERT_EQ(telemetry_capture.count, 6U);
    EXPECT_EQ(telemetry_capture.peer_ids[4U], 22U);
    EXPECT_EQ(telemetry_capture.peer_ids[5U], 22U);

    // Disconnecting the observer (peer 22) must not clear the owner (peer 11).
    msg::LinkStatus observer_closed{};
    observer_closed.timestamp = 1120000U;
    observer_closed.active_client_id = 0U;
    observer_closed.connected = false;
    observer_closed.heartbeat_valid = false;
    observer_closed.valid = true;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 22U, observer_closed);
    EXPECT_FALSE(subscription.update(observed));

    owner.timestamp = 1130000U;
    owner.timestamp_sample = 1130000U;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 11U, owner);
    ASSERT_TRUE(subscription.update(observed));
    EXPECT_TRUE(observed.connected);
    EXPECT_EQ(observed.active_client_id, 11U);
    EXPECT_EQ(telemetry_capture.count, 6U);
    msg::LinkStatus owner_lost{};
    owner_lost.timestamp = 2000000U;
    owner_lost.active_client_id = 0U;
    owner_lost.connected = false;
    owner_lost.heartbeat_valid = false;
    owner_lost.valid = true;
    owner_lost.rssi_dbm = -45;
    owner_lost.rssi_timestamp_sample = 1990000U;
    owner_lost.signal_quality = msg::SignalQuality::Good;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 11U, owner_lost);

    ASSERT_TRUE(subscription.update(observed));
    EXPECT_FALSE(observed.connected);
    EXPECT_FALSE(observed.heartbeat_valid);
    EXPECT_EQ(observed.active_client_id, 0U);
    EXPECT_EQ(observed.rssi_dbm, 0);
    EXPECT_EQ(observed.rssi_timestamp_sample, 0U);
    EXPECT_EQ(observed.signal_quality, msg::SignalQuality::Unknown);
    EXPECT_EQ(telemetry_capture.count, 6U);
}

TEST(WifiLinkTopicBridge, RetriesOnlyPeerTelemetryThatFailedToQueue)
{
    HostMutex topic_mutex;
    HostMutex callback_mutex;
    FlightTopics topics(topic_mutex, callback_mutex);
    PeerTelemetryCapture capture{};
    capture.fail_next_count = 1U;
    app::WifiLinkTopicBridge bridge(topics, &capture_peer_telemetry, &capture);

    msg::LinkStatus status{};
    status.timestamp = 1000000U;
    status.timestamp_sample = 1000000U;
    status.rssi_timestamp_sample = 995000U;
    status.rssi_dbm = -48;
    status.signal_quality = msg::SignalQuality::Good;
    status.active_client_id = 11U;
    status.connected = true;
    status.heartbeat_valid = true;
    status.valid = true;

    app::WifiLinkTopicBridge::publish_link_status(&bridge, 11U, status);
    EXPECT_EQ(capture.attempt_count, 2U);
    EXPECT_EQ(capture.count, 1U); // RSSI queued, quality enqueue failed.

    status.timestamp = 1050000U;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 11U, status);
    EXPECT_EQ(capture.attempt_count, 2U); // Retry interval has not elapsed.

    status.timestamp = 1100000U;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 11U, status);
    EXPECT_EQ(capture.attempt_count, 3U); // Retry quality only.
    EXPECT_EQ(capture.count, 2U);
    EXPECT_EQ(capture.message_ids[1U], MAVLINK_MSG_ID_NAMED_VALUE_INT);

    status.timestamp = 1200000U;
    app::WifiLinkTopicBridge::publish_link_status(&bridge, 11U, status);
    EXPECT_EQ(capture.attempt_count, 3U); // No duplicate successful frames.
    EXPECT_EQ(capture.count, 2U);
}

TEST(WifiLinkTopicBridge, PublishesOnlyAuthenticatedAdapterInputs)
{
    HostMutex topic_mutex;
    HostMutex callback_mutex;
    FlightTopics topics(topic_mutex, callback_mutex);
    app::WifiLinkTopicBridge bridge(topics);
    middleware::uorb::Subscription<msg::ManualControlInput> manual_subscription(
        topics.manual_control_input);
    middleware::uorb::Subscription<msg::VehicleCommand> command_subscription(
        topics.vehicle_command);

    msg::ManualControlInput manual{};
    manual.timestamp = 100U;
    manual.timestamp_sample = 100U;
    manual.valid = true;
    EXPECT_TRUE(app::WifiLinkTopicBridge::publish_manual_control(&bridge, manual));

    msg::VehicleCommand command{};
    command.timestamp = 200U;
    command.timestamp_sample = 200U;
    command.valid = true;
    EXPECT_TRUE(app::WifiLinkTopicBridge::publish_vehicle_command(&bridge, command));

    msg::ManualControlInput observed_manual{};
    msg::VehicleCommand observed_command{};
    EXPECT_TRUE(manual_subscription.update(observed_manual));
    EXPECT_TRUE(command_subscription.update(observed_command));
    EXPECT_EQ(observed_manual.timestamp_sample, 100U);
    EXPECT_EQ(observed_command.timestamp_sample, 200U);

    EXPECT_FALSE(app::WifiLinkTopicBridge::publish_manual_control(nullptr, manual));
    EXPECT_FALSE(app::WifiLinkTopicBridge::publish_vehicle_command(nullptr, command));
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
