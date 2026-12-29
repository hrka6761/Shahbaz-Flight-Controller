#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "common/mavlink.h"
#include "shahbaz/modules/wifi_link/MavlinkMessageMapper.hpp"
#include "shahbaz/modules/wifi_link/MavlinkSequenceTracker.hpp"
#include "shahbaz/modules/wifi_link/HeartbeatMonitor.hpp"
#include "shahbaz/modules/wifi_link/ControlSessionManager.hpp"
#include "shahbaz/modules/wifi_link/RssiClassifier.hpp"

namespace {

using shahbaz::modules::wifi_link::MappingStatus;
using shahbaz::modules::wifi_link::MavlinkMessageMapper;
using shahbaz::modules::wifi_link::MavlinkSequenceTracker;
using shahbaz::modules::wifi_link::MavlinkTarget;
using shahbaz::modules::wifi_link::SequenceStatus;
using shahbaz::modules::wifi_link::HeartbeatMonitor;
using shahbaz::modules::wifi_link::ControlSessionManager;
using shahbaz::modules::wifi_link::ControlClaimResult;
using shahbaz::modules::wifi_link::RssiClassifier;
using shahbaz::modules::wifi_link::RssiThresholds;

mavlink_message_t make_manual_control(
    const std::uint8_t target,
    const std::int16_t x,
    const std::int16_t y,
    const std::int16_t z,
    const std::int16_t r) {
    mavlink_message_t message{};
    (void)mavlink_msg_manual_control_pack(
        255U, MAV_COMP_ID_MISSIONPLANNER, &message,
        target, x, y, z, r, 0U, 0U, 0U,
        0, 0, 0, 0, 0, 0, 0, 0);
    return message;
}

mavlink_message_t make_command_long(
    const std::uint8_t target_system,
    const std::uint8_t target_component,
    const std::uint16_t command,
    const float param1 = 0.0F,
    const float param2 = 0.0F,
    const float param7 = 0.0F) {
    mavlink_message_t message{};
    (void)mavlink_msg_command_long_pack(
        255U, MAV_COMP_ID_MISSIONPLANNER, &message,
        target_system, target_component, command, 0U,
        param1, param2, 0.0F, 0.0F, 0.0F, 0.0F, param7);
    return message;
}

} // namespace

TEST(MavlinkSequenceTracker, ExtendsSequenceAcrossEightBitWrap) {
    MavlinkSequenceTracker tracker{};
    EXPECT_EQ(tracker.observe(254U).status, SequenceStatus::Accepted);
    EXPECT_EQ(tracker.observe(255U).extended_sequence, 255U);
    const auto wrapped = tracker.observe(0U);
    EXPECT_EQ(wrapped.status, SequenceStatus::Accepted);
    EXPECT_EQ(wrapped.extended_sequence, 256U);
    EXPECT_EQ(tracker.observe(1U).extended_sequence, 257U);
}

TEST(MavlinkSequenceTracker, RejectsDuplicatesAndOutOfOrderFrames) {
    MavlinkSequenceTracker tracker{};
    (void)tracker.observe(20U);
    EXPECT_EQ(tracker.observe(20U).status, SequenceStatus::Duplicate);
    EXPECT_EQ(tracker.observe(19U).status, SequenceStatus::OutOfOrder);
    EXPECT_EQ(tracker.extended_sequence(), 20U);
    EXPECT_EQ(tracker.observe(21U).status, SequenceStatus::Accepted);
    EXPECT_EQ(tracker.extended_sequence(), 21U);
}

TEST(MavlinkSequenceTracker, ResetStartsANewPeerSequenceSpace) {
    MavlinkSequenceTracker tracker{};
    (void)tracker.observe(250U);
    tracker.reset();
    EXPECT_FALSE(tracker.initialized());
    const auto first = tracker.observe(5U);
    EXPECT_EQ(first.status, SequenceStatus::Accepted);
    EXPECT_EQ(first.extended_sequence, 5U);
}

TEST(MavlinkMessageMapper, MapsManualControlAxesUsingMavlinkCommonSemantics) {
    const auto message = make_manual_control(1U, 1000, -500, 750, 250);
    shahbaz::msg::ManualControlInput output{};
    const auto status = MavlinkMessageMapper::manual_control(
        message, MavlinkTarget{1U, MAV_COMP_ID_AUTOPILOT1},
        42U, 257U, 1000000U, output);

    EXPECT_EQ(status, MappingStatus::Accepted);
    EXPECT_TRUE(output.valid);
    EXPECT_EQ(output.client_id, 42U);
    EXPECT_EQ(output.seq, 257U);
    EXPECT_EQ(output.timestamp, 1000000U);
    EXPECT_EQ(output.timestamp_sample, 1000000U);
    EXPECT_FLOAT_EQ(output.pitch, 1.0F);     // MAVLink x -> pitch
    EXPECT_FLOAT_EQ(output.roll, -0.5F);     // MAVLink y -> roll
    EXPECT_FLOAT_EQ(output.yaw, 0.25F);      // MAVLink r -> yaw
    EXPECT_FLOAT_EQ(output.throttle, 0.75F); // non-reversible multicopter thrust
    EXPECT_FALSE(output.takeover_requested);
}

TEST(MavlinkMessageMapper, RejectsManualControlFromWrongTargetOrUnauthenticatedPeer) {
    const auto message = make_manual_control(2U, 0, 0, 500, 0);
    shahbaz::msg::ManualControlInput output{};
    EXPECT_EQ(MavlinkMessageMapper::manual_control(
        message, MavlinkTarget{1U, MAV_COMP_ID_AUTOPILOT1},
        42U, 1U, 100U, output), MappingStatus::WrongTarget);
    EXPECT_FALSE(output.valid);

    EXPECT_EQ(MavlinkMessageMapper::manual_control(
        message, MavlinkTarget{2U, MAV_COMP_ID_AUTOPILOT1},
        0U, 1U, 100U, output), MappingStatus::InvalidPeer);
    EXPECT_FALSE(output.valid);
}

TEST(MavlinkMessageMapper, RejectsInvalidManualControlAxesAndReverseThrust) {
    shahbaz::msg::ManualControlInput output{};

    auto message = make_manual_control(1U, INT16_MAX, 0, 500, 0);
    EXPECT_EQ(MavlinkMessageMapper::manual_control(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::InvalidAxis);
    EXPECT_FALSE(output.valid);

    message = make_manual_control(1U, 0, 0, -1, 0);
    EXPECT_EQ(MavlinkMessageMapper::manual_control(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::InvalidAxis);
    EXPECT_FALSE(output.valid);

    message = make_manual_control(1U, 0, 0, 1001, 0);
    EXPECT_EQ(MavlinkMessageMapper::manual_control(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::InvalidAxis);
    EXPECT_FALSE(output.valid);
}

TEST(MavlinkMessageMapper, MapsArmAndDisarmCommandsWithoutForceOverride) {
    shahbaz::msg::VehicleCommand output{};
    auto message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_COMPONENT_ARM_DISARM, 1.0F, 0.0F);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 5U, 200U, output),
        MappingStatus::Accepted);
    EXPECT_TRUE(output.valid);
    EXPECT_EQ(output.command, shahbaz::msg::VehicleCommandId::Arm);
    EXPECT_EQ(output.source_client_id, 42U);
    EXPECT_EQ(output.sequence, 5U);

    message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_COMPONENT_ARM_DISARM, 0.0F, 0.0F);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 6U, 300U, output),
        MappingStatus::Accepted);
    EXPECT_EQ(output.command, shahbaz::msg::VehicleCommandId::Disarm);

    message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_COMPONENT_ARM_DISARM, 1.0F, 21196.0F);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 7U, 400U, output),
        MappingStatus::InvalidParameter);
    EXPECT_FALSE(output.valid);
}

TEST(MavlinkMessageMapper, MapsTakeoffAltitudeLandAndExplicitTakeover) {
    shahbaz::msg::VehicleCommand output{};
    auto message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_NAV_TAKEOFF, 0.0F, 0.0F, 2.5F);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 8U, 500U, output),
        MappingStatus::Accepted);
    EXPECT_EQ(output.command, shahbaz::msg::VehicleCommandId::Takeoff);
    EXPECT_FLOAT_EQ(output.param[0U], 2.5F);

    message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_NAV_LAND);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 9U, 600U, output),
        MappingStatus::Accepted);
    EXPECT_EQ(output.command, shahbaz::msg::VehicleCommandId::Land);

    message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_USER_1, 1.0F);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 10U, 700U, output),
        MappingStatus::Accepted);
    EXPECT_EQ(output.command, shahbaz::msg::VehicleCommandId::TakeoverControl);
}

TEST(MavlinkMessageMapper, RejectsWrongCommandTargetAndUnsupportedCommand) {
    shahbaz::msg::VehicleCommand output{};
    auto message = make_command_long(
        2U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_NAV_LAND);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::WrongTarget);
    EXPECT_FALSE(output.valid);

    message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::UnsupportedCommand);
    EXPECT_FALSE(output.valid);
}

TEST(MavlinkMessageMapper, RejectsNegativeTakeoffAndInvalidClaimCommand) {
    shahbaz::msg::VehicleCommand output{};
    auto message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_NAV_TAKEOFF, 0.0F, 0.0F, -1.0F);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::InvalidParameter);

    message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_USER_1, 0.0F);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::InvalidParameter);
}


namespace {

mavlink_message_t make_gcs_heartbeat(
    const std::uint8_t system_id = 255U,
    const std::uint8_t component_id = MAV_COMP_ID_MISSIONPLANNER,
    const std::uint8_t type = MAV_TYPE_GCS,
    const std::uint8_t autopilot = MAV_AUTOPILOT_INVALID) {
    mavlink_message_t message{};
    (void)mavlink_msg_heartbeat_pack(
        system_id, component_id, &message,
        type, autopilot, 0U, 0U, MAV_STATE_ACTIVE);
    return message;
}

} // namespace

TEST(HeartbeatMonitor, RequiresAuthenticatedGcsHeartbeatAndExpiresAfterThreeSeconds) {
    HeartbeatMonitor monitor{};
    const auto heartbeat = make_gcs_heartbeat();
    constexpr std::uint64_t kNow = 1000000U;
    EXPECT_TRUE(monitor.observe(12U, heartbeat, kNow));
    EXPECT_TRUE(monitor.fresh(12U, kNow));
    EXPECT_TRUE(monitor.fresh(12U, kNow + 3000000U));
    EXPECT_FALSE(monitor.fresh(12U, kNow + 3000001U));
    EXPECT_FALSE(monitor.fresh(13U, kNow + 100U));
    EXPECT_EQ(monitor.source_system_id(), 255U);
    EXPECT_EQ(monitor.source_component_id(), MAV_COMP_ID_MISSIONPLANNER);
}

TEST(HeartbeatMonitor, RejectsInvalidPeerNonGcsAndAutopilotHeartbeat) {
    HeartbeatMonitor monitor{};
    const auto heartbeat = make_gcs_heartbeat();
    EXPECT_FALSE(monitor.observe(0U, heartbeat, 100U));
    EXPECT_FALSE(monitor.seen());

    const auto autopilot_heartbeat =
        make_gcs_heartbeat(255U, MAV_COMP_ID_MISSIONPLANNER,
                           MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_PX4);
    EXPECT_FALSE(monitor.observe(12U, autopilot_heartbeat, 100U));
    EXPECT_FALSE(monitor.seen());

    const auto wrong_autopilot =
        make_gcs_heartbeat(255U, MAV_COMP_ID_MISSIONPLANNER,
                           MAV_TYPE_GCS, MAV_AUTOPILOT_PX4);
    EXPECT_FALSE(monitor.observe(12U, wrong_autopilot, 100U));
    EXPECT_FALSE(monitor.seen());
}

TEST(HeartbeatMonitor, RejectsMonotonicTimeRegressionForSamePeer) {
    HeartbeatMonitor monitor{};
    const auto heartbeat = make_gcs_heartbeat();
    ASSERT_TRUE(monitor.observe(12U, heartbeat, 200U));
    EXPECT_FALSE(monitor.observe(12U, heartbeat, 199U));
    EXPECT_EQ(monitor.last_heartbeat_us(), 200U);
}

TEST(HeartbeatMonitor, LocksMavlinkSystemAndComponentIdentityPerPeer)
{
    HeartbeatMonitor monitor{};
    const auto original = make_gcs_heartbeat(
        255U, MAV_COMP_ID_MISSIONPLANNER);
    ASSERT_TRUE(monitor.observe(12U, original, 100U));

    const auto foreign_system = make_gcs_heartbeat(
        254U, MAV_COMP_ID_MISSIONPLANNER);
    EXPECT_FALSE(monitor.observe(12U, foreign_system, 200U));

    const auto foreign_component = make_gcs_heartbeat(
        255U, 191U);
    EXPECT_FALSE(monitor.observe(12U, foreign_component, 300U));

    EXPECT_EQ(monitor.source_system_id(), 255U);
    EXPECT_EQ(monitor.source_component_id(), MAV_COMP_ID_MISSIONPLANNER);
    EXPECT_EQ(monitor.last_heartbeat_us(), 100U);
    EXPECT_TRUE(monitor.fresh(12U, 3000100U));
}

TEST(ControlSessionManager, GrantsOneOwnerAndRejectsOtherAuthenticatedPeers) {
    ControlSessionManager sessions{};
    EXPECT_EQ(sessions.claim(0U, true, true), ControlClaimResult::InvalidPeer);
    EXPECT_EQ(sessions.claim(10U, false, true), ControlClaimResult::Unauthenticated);
    EXPECT_EQ(sessions.claim(10U, true, false), ControlClaimResult::HeartbeatMissing);
    EXPECT_FALSE(sessions.occupied());

    EXPECT_EQ(sessions.claim(10U, true, true), ControlClaimResult::Granted);
    EXPECT_TRUE(sessions.is_owner(10U));
    EXPECT_EQ(sessions.claim(10U, true, true), ControlClaimResult::AlreadyOwner);
    EXPECT_EQ(sessions.claim(11U, true, true), ControlClaimResult::Busy);
    EXPECT_EQ(sessions.owner_peer_id(), 10U);
    EXPECT_FALSE(sessions.release(11U));
    EXPECT_TRUE(sessions.is_owner(10U));
    EXPECT_TRUE(sessions.release(10U));
    EXPECT_FALSE(sessions.occupied());
    EXPECT_EQ(sessions.claim(11U, true, true), ControlClaimResult::Granted);
}

TEST(ControlSessionManager, ResetClearsTheControlLease) {
    ControlSessionManager sessions{};
    ASSERT_EQ(sessions.claim(20U, true, true), ControlClaimResult::Granted);
    sessions.reset();
    EXPECT_FALSE(sessions.occupied());
    EXPECT_FALSE(sessions.is_owner(20U));
}

TEST(RssiClassifier, UsesConfiguredThresholdsAndThreeQualityLevels) {
    const RssiThresholds thresholds{-60, -75};
    EXPECT_EQ(RssiClassifier::classify(-50, true, thresholds),
              shahbaz::msg::SignalQuality::Good);
    EXPECT_EQ(RssiClassifier::classify(-60, true, thresholds),
              shahbaz::msg::SignalQuality::Good);
    EXPECT_EQ(RssiClassifier::classify(-61, true, thresholds),
              shahbaz::msg::SignalQuality::Weak);
    EXPECT_EQ(RssiClassifier::classify(-75, true, thresholds),
              shahbaz::msg::SignalQuality::Weak);
    EXPECT_EQ(RssiClassifier::classify(-76, true, thresholds),
              shahbaz::msg::SignalQuality::Critical);
}

TEST(RssiClassifier, InvalidMeasurementsOrUncalibratedThresholdsAreUnknown) {
    const RssiThresholds thresholds{-60, -75};
    EXPECT_EQ(RssiClassifier::classify(-70, false, thresholds),
              shahbaz::msg::SignalQuality::Unknown);
    EXPECT_EQ(RssiClassifier::classify(-128, true, thresholds),
              shahbaz::msg::SignalQuality::Unknown);
    EXPECT_EQ(RssiClassifier::classify(1, true, thresholds),
              shahbaz::msg::SignalQuality::Unknown);
    EXPECT_EQ(RssiClassifier::classify(-70, true, RssiThresholds{}),
              shahbaz::msg::SignalQuality::Unknown);
    EXPECT_EQ(RssiClassifier::classify(-70, true, RssiThresholds{-70, -60}),
              shahbaz::msg::SignalQuality::Unknown);
}


TEST(MavlinkMessageMapper, RejectsInfiniteAndNonDefaultReservedParameters)
{
    shahbaz::msg::VehicleCommand output{};
    auto message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_COMPONENT_ARM_DISARM,
        1.0F, std::numeric_limits<float>::infinity());
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::InvalidParameter);
    EXPECT_FALSE(output.valid);

    (void)mavlink_msg_command_long_pack(
        255U, MAV_COMP_ID_MISSIONPLANNER, &message,
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_NAV_LAND, 0U,
        0.0F, 0.0F, 5.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 2U, 200U, output),
        MappingStatus::InvalidParameter);
    EXPECT_FALSE(output.valid);
}

TEST(MavlinkMessageMapper, RejectsInfiniteTakeoffAltitude)
{
    shahbaz::msg::VehicleCommand output{};
    auto message = make_command_long(
        1U, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_NAV_TAKEOFF,
        0.0F, 0.0F, std::numeric_limits<float>::infinity());
    EXPECT_EQ(MavlinkMessageMapper::command_long(
        message, MavlinkTarget{}, 42U, 1U, 100U, output),
        MappingStatus::InvalidParameter);
    EXPECT_FALSE(output.valid);
}
