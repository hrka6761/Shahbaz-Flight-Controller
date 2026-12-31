#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <gtest/gtest.h>

#include "common/mavlink.h"
#include "shahbaz/modules/wifi_link/WifiLink.hpp"
#include "shahbaz/modules/wifi_link/MavlinkTelemetryEncoder.hpp"

namespace shahbaz::modules::wifi_link::testing {
class PeerSessionFactory final {
public:
    [[nodiscard]] static DtlsPeerSession established(
        const std::uint32_t peer_id) noexcept
    {
        return DtlsPeerSession{peer_id};
    }
};
} // namespace shahbaz::modules::wifi_link::testing

namespace {

using shahbaz::modules::wifi_link::DtlsPeerSession;
using shahbaz::modules::wifi_link::WifiLink;
using shahbaz::modules::wifi_link::kMaxWifiDatagramBytes;
using shahbaz::modules::wifi_link::testing::PeerSessionFactory;

static_assert(!std::is_copy_constructible<DtlsPeerSession>::value,
              "DTLS peer session capabilities must be move-only");
static_assert(std::is_move_constructible<DtlsPeerSession>::value,
              "DTLS peer session capabilities must be movable");
static_assert(!std::is_move_assignable<DtlsPeerSession>::value,
              "DTLS peer session handles must not be overwritten");

[[nodiscard]] DtlsPeerSession make_dtls_peer(const std::uint32_t peer_id) noexcept
{
    return PeerSessionFactory::established(peer_id);
}
using shahbaz::modules::wifi_link::WifiLinkCallbacks;
using shahbaz::modules::wifi_link::WifiLinkConfig;
using shahbaz::modules::wifi_link::WifiLinkReceiveStatus;

struct WireFrame final {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
    std::size_t length{0U};
};

WireFrame serialize(const mavlink_message_t& message)
{
    WireFrame frame{};
    frame.length = mavlink_msg_to_send_buffer(frame.bytes.data(), &message);
    return frame;
}

WireFrame make_heartbeat(
    const std::uint8_t system_id = 255U,
    const std::uint8_t component_id = MAV_COMP_ID_MISSIONPLANNER)
{
    mavlink_message_t message{};
    (void)mavlink_msg_heartbeat_pack(
        system_id, component_id, &message,
        MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0U, 0U, MAV_STATE_ACTIVE);
    return serialize(message);
}

WireFrame make_claim(
    const std::uint8_t system_id = 255U,
    const std::uint8_t component_id = MAV_COMP_ID_MISSIONPLANNER)
{
    mavlink_message_t message{};
    (void)mavlink_msg_command_long_pack(
        system_id, component_id, &message,
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_USER_1, 0U,
        1.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    return serialize(message);
}

WireFrame make_manual_control()
{
    mavlink_message_t message{};
    (void)mavlink_msg_manual_control_pack(
        255U, MAV_COMP_ID_MISSIONPLANNER, &message,
        1U, 250, -500, 750, 100, 0U, 0U,
        0, 0, 0, 0, 0, 0, 0, 0, 0);
    return serialize(message);
}

WireFrame make_land_command()
{
    mavlink_message_t message{};
    (void)mavlink_msg_command_long_pack(
        255U, MAV_COMP_ID_MISSIONPLANNER, &message,
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_NAV_LAND, 0U,
        0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    return serialize(message);
}

WireFrame make_timesync(
    const std::int64_t tc1,
    const std::int64_t ts1,
    const std::uint8_t target_system = 0U,
    const std::uint8_t target_component = 0U)
{
    mavlink_message_t message{};
    (void)mavlink_msg_timesync_pack(
        255U, MAV_COMP_ID_MISSIONPLANNER, &message,
        tc1, ts1, target_system, target_component);
    return serialize(message);
}

struct Capture final {
    std::array<shahbaz::msg::ManualControlInput, 8U> manual{};
    std::array<shahbaz::msg::VehicleCommand, 8U> commands{};
    std::array<mavlink_command_ack_t, 8U> acknowledgements{};
    std::array<std::uint32_t, 8U> ack_peers{};
    std::array<std::uint32_t, 8U> telemetry_peers{};
    std::array<std::uint32_t, 8U> telemetry_message_ids{};
    std::array<float, 8U> telemetry_float_values{};
    std::array<mavlink_timesync_t, 8U> timesync_responses{};
    std::array<std::uint32_t, 8U> timesync_peers{};
    std::size_t timesync_count{0U};
    std::array<shahbaz::msg::LinkStatus, 8U> links{};
    std::array<std::uint32_t, 8U> link_peers{};
    std::size_t manual_count{0U};
    std::size_t command_count{0U};
    std::size_t ack_count{0U};
    std::size_t telemetry_count{0U};
    std::size_t link_count{0U};
};

bool publish_manual(void* context,
                    const shahbaz::msg::ManualControlInput& input) noexcept
{
    auto& capture = *static_cast<Capture*>(context);
    if (capture.manual_count >= capture.manual.size()) {
        return false;
    }
    capture.manual[capture.manual_count++] = input;
    return true;
}

bool publish_command(void* context,
                     const shahbaz::msg::VehicleCommand& command) noexcept
{
    auto& capture = *static_cast<Capture*>(context);
    if (capture.command_count >= capture.commands.size()) {
        return false;
    }
    capture.commands[capture.command_count++] = command;
    return true;
}

void send_mavlink(void* context, const std::uint32_t peer_id,
                  const mavlink_message_t& message) noexcept
{
    auto& capture = *static_cast<Capture*>(context);
    if (message.msgid == MAVLINK_MSG_ID_COMMAND_ACK) {
        if (capture.ack_count >= capture.acknowledgements.size()) {
            return;
        }
        mavlink_msg_command_ack_decode(
            &message, &capture.acknowledgements[capture.ack_count]);
        capture.ack_peers[capture.ack_count] = peer_id;
        ++capture.ack_count;
        return;
    }
    if (message.msgid == MAVLINK_MSG_ID_TIMESYNC) {
        if (capture.timesync_count >= capture.timesync_responses.size()) {
            return;
        }
        mavlink_msg_timesync_decode(
            &message, &capture.timesync_responses[capture.timesync_count]);
        capture.timesync_peers[capture.timesync_count] = peer_id;
        ++capture.timesync_count;
        return;
    }
    if (capture.telemetry_count < capture.telemetry_peers.size()) {
        const std::size_t index = capture.telemetry_count;
        capture.telemetry_peers[index] = peer_id;
        capture.telemetry_message_ids[index] = message.msgid;
        if (message.msgid == MAVLINK_MSG_ID_NAMED_VALUE_FLOAT) {
            mavlink_named_value_float_t named{};
            mavlink_msg_named_value_float_decode(&message, &named);
            capture.telemetry_float_values[index] = named.value;
        }
        ++capture.telemetry_count;
    }
}

void publish_link(void* context, const std::uint32_t peer_id,
                  const shahbaz::msg::LinkStatus& status) noexcept
{
    auto& capture = *static_cast<Capture*>(context);
    if (capture.link_count >= capture.links.size()) {
        return;
    }
    capture.links[capture.link_count] = status;
    capture.link_peers[capture.link_count] = peer_id;
    ++capture.link_count;
}

WifiLinkCallbacks callbacks_for(Capture& capture)
{
    WifiLinkCallbacks callbacks{};
    callbacks.context = &capture;
    callbacks.publish_manual_control = &publish_manual;
    callbacks.publish_vehicle_command = &publish_command;
    callbacks.send_mavlink = &send_mavlink;
    callbacks.publish_link_status = &publish_link;
    return callbacks;
}

WifiLink make_link()
{
    WifiLinkConfig config{};
    config.rssi = {-60, -75};
    return WifiLink(config);
}

void receive(WifiLink& link, const std::uint32_t peer_id,
             const WireFrame& frame, const std::uint64_t now_us,
             const WifiLinkCallbacks& callbacks,
             const std::int8_t rssi = -55)
{
    ASSERT_GT(frame.length, 0U);
    const auto session = make_dtls_peer(peer_id);
    const auto result = link.receive(
        session, rssi, true, frame.bytes.data(), frame.length,
        now_us, callbacks);
    EXPECT_EQ(result.status, WifiLinkReceiveStatus::Accepted);
    EXPECT_EQ(result.parsed_frames, 1U);
}

} // namespace

TEST(WifiLink, RejectsInvalidSessionAndDatagramsBeforeParsing)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);
    const auto heartbeat = make_heartbeat();

    const auto invalid_session = make_dtls_peer(0U);
    const auto rejected_session = link.receive(
        invalid_session, -50, true, heartbeat.bytes.data(), heartbeat.length,
        1000000U, callbacks);
    EXPECT_EQ(rejected_session.status, WifiLinkReceiveStatus::InvalidPeerSession);

    const auto valid_session = make_dtls_peer(10U);
    const auto invalid = link.receive(
        valid_session, -50, true, nullptr, heartbeat.length,
        1000000U, callbacks);
    EXPECT_EQ(invalid.status, WifiLinkReceiveStatus::InvalidArgument);
    EXPECT_FALSE(link.link_status(10U, 1000000U).valid);

    std::array<std::uint8_t, kMaxWifiDatagramBytes + 1U> oversized{};
    const auto too_large = link.receive(
        valid_session, -50, true, oversized.data(), oversized.size(),
        1000000U, callbacks);
    EXPECT_EQ(too_large.status, WifiLinkReceiveStatus::DatagramTooLarge);
    EXPECT_EQ(capture.manual_count, 0U);
    EXPECT_EQ(capture.command_count, 0U);
}

TEST(WifiLink, RequiresFreshHeartbeatAndExplicitClaimBeforeControl)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);
    const auto claim_without_heartbeat = make_claim();

    receive(link, 10U, claim_without_heartbeat, 1000000U, callbacks);
    ASSERT_EQ(capture.ack_count, 1U);
    EXPECT_EQ(capture.acknowledgements[0U].result,
              MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(link.owner_peer_id(), 0U);

    receive(link, 10U, make_heartbeat(), 1000100U, callbacks);
    receive(link, 10U, make_claim(), 1000200U, callbacks);
    ASSERT_EQ(capture.ack_count, 2U);
    EXPECT_EQ(capture.acknowledgements[1U].result, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(link.owner_peer_id(), 10U);
    EXPECT_FALSE(link.awaiting_takeover());
}

TEST(WifiLink, BindsMavlinkSourceIdentityToAuthenticatedDtlsPeer)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);

    // A different MAVLink system ID inside the same authenticated DTLS
    // session cannot claim control or move the accepted source identity.
    receive(link, 10U, make_claim(254U), 1000100U, callbacks);
    EXPECT_EQ(capture.ack_count, 0U);
    EXPECT_EQ(link.owner_peer_id(), 0U);

    // A component-ID change is rejected by the same source-binding rule.
    receive(link, 10U, make_claim(255U, 191U), 1000200U, callbacks);
    EXPECT_EQ(capture.ack_count, 0U);
    EXPECT_EQ(link.owner_peer_id(), 0U);

    // The original authenticated GCS identity remains able to claim.
    receive(link, 10U, make_claim(), 1000300U, callbacks);
    ASSERT_EQ(capture.ack_count, 1U);
    EXPECT_EQ(capture.acknowledgements[0U].result, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(link.owner_peer_id(), 10U);
}

TEST(WifiLink, AllowsOnlyTheFirstClaimingPeerToControl)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);
    receive(link, 20U, make_heartbeat(), 1000100U, callbacks);
    receive(link, 10U, make_claim(), 1000200U, callbacks);
    receive(link, 20U, make_claim(), 1000300U, callbacks);

    ASSERT_EQ(capture.ack_count, 2U);
    EXPECT_EQ(capture.ack_peers[0U], 10U);
    EXPECT_EQ(capture.acknowledgements[0U].result, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(capture.ack_peers[1U], 20U);
    EXPECT_EQ(capture.acknowledgements[1U].result,
              MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(link.owner_peer_id(), 10U);

    receive(link, 20U, make_manual_control(), 1000400U, callbacks);
    EXPECT_EQ(capture.manual_count, 0U);
    receive(link, 10U, make_manual_control(), 1000500U, callbacks);
    ASSERT_EQ(capture.manual_count, 1U);
    EXPECT_EQ(capture.manual[0U].client_id, 10U);
    EXPECT_FLOAT_EQ(capture.manual[0U].roll, -0.5F);
    EXPECT_FLOAT_EQ(capture.manual[0U].pitch, 0.25F);
    EXPECT_FLOAT_EQ(capture.manual[0U].throttle, 0.75F);
}

TEST(WifiLink, NonOwnerCommandIsAcknowledgedAsNotInControl)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);
    receive(link, 20U, make_heartbeat(), 1000100U, callbacks);
    receive(link, 10U, make_claim(), 1000200U, callbacks);
    receive(link, 20U, make_land_command(), 1000300U, callbacks);

    ASSERT_EQ(capture.ack_count, 2U);
    EXPECT_EQ(capture.acknowledgements[1U].command, MAV_CMD_NAV_LAND);
    EXPECT_EQ(capture.acknowledgements[1U].result,
              MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_EQ(capture.command_count, 0U);
}

TEST(WifiLink, ExpiresOwnerAndRequiresExplicitTakeoverAfterHeartbeatLoss)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);
    receive(link, 10U, make_claim(), 1000100U, callbacks);
    ASSERT_EQ(link.owner_peer_id(), 10U);

    link.tick(4000101U, callbacks);
    EXPECT_EQ(link.owner_peer_id(), 0U);
    EXPECT_TRUE(link.awaiting_takeover());
    const auto stale_status = link.link_status(10U, 4000101U);
    EXPECT_FALSE(stale_status.connected);
    EXPECT_FALSE(stale_status.heartbeat_valid);
    EXPECT_TRUE(stale_status.awaiting_takeover);
    EXPECT_EQ(stale_status.active_client_id, 0U);

    receive(link, 10U, make_heartbeat(), 4000200U, callbacks);
    EXPECT_EQ(link.owner_peer_id(), 0U);
    receive(link, 10U, make_claim(), 4000300U, callbacks);
    EXPECT_EQ(link.owner_peer_id(), 10U);
    EXPECT_FALSE(link.awaiting_takeover());
}

TEST(WifiLink, ClosingOwnerTransportReleasesLease)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);
    receive(link, 10U, make_claim(), 1000100U, callbacks);
    ASSERT_EQ(link.owner_peer_id(), 10U);

    const std::size_t link_events_before_close = capture.link_count;
    link.transport_closed(10U, 1000200U, callbacks);
    EXPECT_EQ(link.owner_peer_id(), 0U);
    EXPECT_TRUE(link.awaiting_takeover());
    EXPECT_FALSE(link.link_status(10U, 1000200U).valid);
    ASSERT_GT(capture.link_count, link_events_before_close);
    const auto& disconnected = capture.links[link_events_before_close];
    EXPECT_TRUE(disconnected.valid);
    EXPECT_FALSE(disconnected.connected);
    EXPECT_FALSE(disconnected.heartbeat_valid);
    EXPECT_EQ(disconnected.active_client_id, 0U);
    EXPECT_TRUE(disconnected.awaiting_takeover);
    EXPECT_EQ(capture.link_peers[link_events_before_close], 10U);
}

TEST(WifiLink, EnforcesFixedPeerCapacity)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);
    const auto heartbeat = make_heartbeat();

    receive(link, 10U, heartbeat, 1000000U, callbacks);
    receive(link, 20U, heartbeat, 1000100U, callbacks);
    const auto third_session = make_dtls_peer(30U);
    const auto third = link.receive(
        third_session, -50, true, heartbeat.bytes.data(), heartbeat.length,
        1000200U, callbacks);
    EXPECT_EQ(third.status, WifiLinkReceiveStatus::PeerCapacityExceeded);
}

TEST(WifiLink, DoesNotTreatUncalibratedRssiAsGood)
{
    WifiLinkConfig config{};
    WifiLink link(config);
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);
    const auto status = link.link_status(10U, 1000000U);
    EXPECT_EQ(status.signal_quality, shahbaz::msg::SignalQuality::Unknown);
    EXPECT_TRUE(status.connected);
    EXPECT_EQ(status.active_client_id, 0U);
}


TEST(WifiLink, RepliesToTimesyncOnlyToTheAuthenticatedPeer)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);
    const auto request = make_timesync(0, 9876543210LL);

    // TIMESYNC is allowed before a control lease or GCS heartbeat exists.
    receive(link, 10U, request, 1000000U, callbacks);
    receive(link, 20U, request, 1500000U, callbacks);

    ASSERT_EQ(capture.timesync_count, 2U);
    EXPECT_EQ(capture.timesync_peers[0U], 10U);
    EXPECT_EQ(capture.timesync_peers[1U], 20U);
    EXPECT_EQ(capture.timesync_responses[0U].tc1, 1000000000LL);
    EXPECT_EQ(capture.timesync_responses[0U].ts1, 9876543210LL);
    EXPECT_EQ(capture.timesync_responses[0U].target_system, 255U);
    EXPECT_EQ(capture.timesync_responses[0U].target_component,
              MAV_COMP_ID_MISSIONPLANNER);
    EXPECT_EQ(capture.timesync_responses[1U].tc1, 1500000000LL);
    EXPECT_EQ(capture.timesync_responses[1U].ts1, 9876543210LL);
    EXPECT_EQ(link.owner_peer_id(), 0U);
    EXPECT_EQ(capture.manual_count, 0U);
    EXPECT_EQ(capture.command_count, 0U);
}

TEST(WifiLink, IgnoresTimesyncResponsesAndRequestsForOtherTargets)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_timesync(123LL, 9876543210LL), 1000000U, callbacks);
    receive(link, 10U, make_timesync(0LL, 9876543210LL, 2U, 1U),
            1000100U, callbacks);

    EXPECT_EQ(capture.timesync_count, 0U);
}

TEST(WifiLink, BroadcastsTelemetryOnlyToPeersWithFreshHeartbeat)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);
    receive(link, 20U, make_heartbeat(), 1000100U, callbacks);

    shahbaz::msg::VehicleStatus vehicle{};
    vehicle.valid = true;
    vehicle.timestamp_sample = 1000000U;
    mavlink_message_t telemetry{};
    ASSERT_TRUE(shahbaz::modules::wifi_link::MavlinkTelemetryEncoder::heartbeat(
        vehicle, 1000200U, shahbaz::modules::wifi_link::MavlinkIdentity{}, telemetry));

    EXPECT_EQ(link.broadcast_telemetry(telemetry, 1000200U, callbacks), 2U);
    ASSERT_EQ(capture.telemetry_count, 2U);
    EXPECT_EQ(capture.telemetry_peers[0U], 10U);
    EXPECT_EQ(capture.telemetry_peers[1U], 20U);
    EXPECT_EQ(capture.telemetry_message_ids[0U], MAVLINK_MSG_ID_HEARTBEAT);

    EXPECT_EQ(link.broadcast_telemetry(telemetry, 5000200U, callbacks), 0U);
}


TEST(WifiLink, ExpiresRssiMeasurementIndependentlyFromHeartbeat)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks, -55);
    auto status = link.link_status(10U, 1000000U);
    EXPECT_EQ(status.rssi_timestamp_sample, 1000000U);
    EXPECT_EQ(status.rssi_dbm, -55);
    EXPECT_NE(status.signal_quality, shahbaz::msg::SignalQuality::Unknown);

    link.tick(1250001U, callbacks);
    status = link.link_status(10U, 1250001U);
    EXPECT_TRUE(status.heartbeat_valid);
    EXPECT_EQ(status.rssi_timestamp_sample, 1000000U);
    EXPECT_EQ(status.signal_quality, shahbaz::msg::SignalQuality::Unknown);
    EXPECT_EQ(status.rssi_dbm, 0);
}


TEST(WifiLink, ReceiveTrafficDoesNotRefreshSampledRssiTimestamp)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);
    const auto session = make_dtls_peer(10U);
    const WireFrame heartbeat = make_heartbeat();

    auto result = link.receive_with_rssi_sample(
        session, -55, true, 1000000U,
        heartbeat.bytes.data(), heartbeat.length, 1000000U, callbacks);
    EXPECT_EQ(result.status, WifiLinkReceiveStatus::Accepted);

    result = link.receive_with_rssi_sample(
        session, -55, true, 1000000U,
        heartbeat.bytes.data(), heartbeat.length, 1200000U, callbacks);
    EXPECT_EQ(result.status, WifiLinkReceiveStatus::Accepted);

    auto status = link.link_status(10U, 1200000U);
    EXPECT_EQ(status.rssi_timestamp_sample, 1000000U);
    EXPECT_EQ(status.rssi_dbm, -55);
    EXPECT_NE(status.signal_quality, shahbaz::msg::SignalQuality::Unknown);

    link.tick(1250001U, callbacks);
    status = link.link_status(10U, 1250001U);
    EXPECT_EQ(status.rssi_timestamp_sample, 1000000U);
    EXPECT_EQ(status.signal_quality, shahbaz::msg::SignalQuality::Unknown);
    EXPECT_EQ(status.rssi_dbm, 0);
}

TEST(WifiLink, SendsPeerSpecificRssiOnlyToItsOwningStation)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks, -52);
    receive(link, 20U, make_heartbeat(), 1000100U, callbacks, -73);

    shahbaz::modules::wifi_link::MavlinkIdentity identity{};
    mavlink_message_t peer10_rssi{};
    mavlink_message_t peer20_rssi{};
    const auto peer10_status = link.link_status(10U, 1000200U);
    const auto peer20_status = link.link_status(20U, 1000200U);
    ASSERT_TRUE(shahbaz::modules::wifi_link::MavlinkTelemetryEncoder::wifi_rssi(
        peer10_status, 1000200U, identity, peer10_rssi));
    ASSERT_TRUE(shahbaz::modules::wifi_link::MavlinkTelemetryEncoder::wifi_rssi(
        peer20_status, 1000200U, identity, peer20_rssi));

    EXPECT_TRUE(link.send_telemetry_to_peer(
        make_dtls_peer(10U), peer10_rssi, 1000200U, callbacks));
    ASSERT_EQ(capture.telemetry_count, 1U);
    EXPECT_EQ(capture.telemetry_peers[0U], 10U);
    EXPECT_EQ(capture.telemetry_message_ids[0U], MAVLINK_MSG_ID_NAMED_VALUE_FLOAT);
    EXPECT_FLOAT_EQ(capture.telemetry_float_values[0U], -52.0F);

    EXPECT_TRUE(link.send_telemetry_to_peer(
        make_dtls_peer(20U), peer20_rssi, 1000200U, callbacks));
    ASSERT_EQ(capture.telemetry_count, 2U);
    EXPECT_EQ(capture.telemetry_peers[1U], 20U);
    EXPECT_FLOAT_EQ(capture.telemetry_float_values[1U], -73.0F);

    EXPECT_FALSE(link.send_telemetry_to_peer(
        make_dtls_peer(30U), peer10_rssi, 1000200U, callbacks));
}

TEST(WifiLink, BroadcastRejectsNonV2OrForeignSystemTelemetry)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);
    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);

    mavlink_message_t foreign{};
    (void)mavlink_msg_heartbeat_pack(
        2U, MAV_COMP_ID_AUTOPILOT1, &foreign,
        MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC,
        0U, 0U, MAV_STATE_STANDBY);
    EXPECT_EQ(link.broadcast_telemetry(foreign, 1000100U, callbacks), 0U);

    mavlink_message_t invalid{};
    invalid.len = 10U;
    EXPECT_EQ(link.broadcast_telemetry(invalid, 1000100U, callbacks), 0U);
}


TEST(WifiLink, ControlLeaseGenerationChangesOnlyForNewGrantedLease)
{
    auto link = make_link();
    Capture capture{};
    const auto callbacks = callbacks_for(capture);

    receive(link, 10U, make_heartbeat(), 1000000U, callbacks);
    receive(link, 10U, make_claim(), 1000100U, callbacks);
    auto status = link.link_status(10U, 1000200U);
    ASSERT_TRUE(status.valid);
    EXPECT_EQ(status.control_lease_generation, 1U);

    // Repeating the claim while still owner does not create a new lease.
    receive(link, 10U, make_claim(), 1000300U, callbacks);
    status = link.link_status(10U, 1000400U);
    EXPECT_EQ(status.control_lease_generation, 1U);

    link.transport_closed(10U, 1000500U, callbacks);
    EXPECT_TRUE(link.awaiting_takeover());

    // A reconnect reusing the same peer ID still receives a new generation.
    receive(link, 10U, make_heartbeat(), 1000600U, callbacks);
    receive(link, 10U, make_claim(), 1000700U, callbacks);
    status = link.link_status(10U, 1000800U);
    EXPECT_TRUE(status.valid);
    EXPECT_EQ(status.active_client_id, 10U);
    EXPECT_FALSE(status.awaiting_takeover);
    EXPECT_EQ(status.control_lease_generation, 2U);
}

