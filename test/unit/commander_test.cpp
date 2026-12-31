#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/commander/Commander.hpp"
#include "shahbaz/modules/commander/CommanderModule.hpp"

using namespace shahbaz::modules::commander;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::test::FakeClock;
using shahbaz::test::HostMutex;

namespace {

shahbaz::platform::hrt_abstime commander_fake_now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

HealthResult healthy_result()
{
    return HealthResult{};
}

} // namespace

TEST(CommanderFailsafe, CommsLossHoldsThenRequestsLandingAtFiveMinutes)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.now = FailsafeMachine::kCommsLossTimeoutUs;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::Normal);

    input.now += 1U;
    const auto hold_output = failsafe.update(input);
    EXPECT_EQ(hold_output.state, FailsafeState::CommsLostHold);
    EXPECT_EQ(hold_output.reason, FailsafeReason::CommunicationsLoss);
    const auto entered = failsafe.hold_start();
    EXPECT_EQ(entered, input.now);

    input.now = entered + FailsafeMachine::kLandingDelayUs - 1U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.now = entered + FailsafeMachine::kLandingDelayUs;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::LandAfterTimeout);
}

TEST(CommanderFailsafe, RecoveryRequiresHeartbeatTakeoverAndFreshCommand)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.now = FailsafeMachine::kCommsLossTimeoutUs + 1U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.now += 130000000U; // 2 min 10 s after entering hold.
    input.heartbeat_valid = true;
    input.takeover = false;
    input.fresh_command = true;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.takeover = true;
    input.fresh_command = false;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.fresh_command = true;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::Normal);
}

TEST(CommanderFailsafe, BarometerFailureDescendsUntilFreshInRangeTof)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.now = 1000000U;
    input.baro_valid = false;
    input.tof_valid = true;
    input.tof_sample_time = input.now;
    input.tof_distance_m = 2.5F; // Outside the declared operating range.

    auto output = failsafe.update(input);
    EXPECT_EQ(output.state, FailsafeState::BaroFailureDescend);
    EXPECT_EQ(output.reason, FailsafeReason::BarometerFailure);
    EXPECT_FLOAT_EQ(output.vertical_speed_setpoint, 0.3F);
    EXPECT_FALSE(output.tof_used);

    input.now += 100000U;
    input.tof_sample_time = input.now;
    input.tof_distance_m = 1.0F;
    output = failsafe.update(input);
    EXPECT_EQ(output.state, FailsafeState::TofFinalLand);
    EXPECT_TRUE(output.tof_used);
    EXPECT_FLOAT_EQ(output.tof_distance_m, 1.0F);
    EXPECT_FLOAT_EQ(output.vertical_speed_setpoint, 0.0F);

    input.now += FailsafeMachine::kTofMaxAgeUs + 1U;
    output = failsafe.update(input);
    EXPECT_EQ(output.state, FailsafeState::BaroFailureDescend);
    EXPECT_FALSE(output.tof_used);
    EXPECT_FLOAT_EQ(output.vertical_speed_setpoint, 0.3F);
}

TEST(CommanderFailsafe, TofFailureWithHealthyBarometerDoesNotInitiateLanding)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.now = 1000U;
    input.heartbeat_valid = true;
    input.tof_valid = false;

    const auto output = failsafe.update(input);
    EXPECT_EQ(output.state, FailsafeState::Normal);
    EXPECT_TRUE(output.sensor_fault);
    EXPECT_EQ(output.reason, FailsafeReason::TofFailure);
    EXPECT_FALSE(output.tof_used);
}

TEST(CommanderFailsafe, BarometerFailureUsesDescentSetpointUntilTofIsUsable)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.now = 1000U;
    input.baro_valid = false;
    input.tof_valid = false;

    const auto output = failsafe.update(input);
    EXPECT_EQ(output.state, FailsafeState::BaroFailureDescend);
    EXPECT_EQ(output.reason, FailsafeReason::BarometerFailure);
    EXPECT_TRUE(output.sensor_fault);
    EXPECT_FALSE(output.tof_used);
    EXPECT_FLOAT_EQ(output.vertical_speed_setpoint, 0.3F);
}

TEST(CommanderFailsafe, ImuFailureDoesNotAssumeImmediateMotorCut)
{
    Commander commander;
    ASSERT_TRUE(commander.arm(healthy_result(), 10U));

    FailsafeInput input{};
    input.now = 20U;
    input.imu_valid = false;
    commander.tick(input);

    EXPECT_EQ(commander.failsafe_state(), FailsafeState::CriticalUndefined);
    EXPECT_EQ(commander.failsafe_output().reason, FailsafeReason::ImuFailure);
    EXPECT_TRUE(commander.status().failsafe);
    EXPECT_TRUE(commander.armed().armed);
    EXPECT_FALSE(commander.armed().force_failsafe);
}

TEST(Commander, ExplicitLandingDisarmsInSameTickAsConfirmedLanding)
{
    Commander commander;
    ASSERT_TRUE(commander.arm(healthy_result(), 10U));
    ASSERT_TRUE(commander.request_auto_land(true));

    FailsafeInput input{};
    input.now = 20U;
    input.land_detected_valid = true;
    input.heartbeat_valid = true;
    input.landed = true;
    commander.tick(input);

    EXPECT_FALSE(commander.armed().armed);
    EXPECT_EQ(commander.status().arming_state, shahbaz::msg::ArmingState::Disarmed);
    EXPECT_EQ(commander.status().nav_state, shahbaz::msg::NavState::Manual);
}

TEST(Commander, FlightTimeStartsAtLiftoffEdgeAndPersistsAfterLanding)
{
    Commander commander;
    ASSERT_TRUE(commander.arm(healthy_result(), 10U));

    FailsafeInput input{};
    input.now = 100U;
    input.land_detected_valid = true;
    input.heartbeat_valid = true;
    input.landed = true;
    commander.tick(input);

    input.now = 10000100U; // Waiting on the ground is not flight time.
    commander.tick(input);
    EXPECT_EQ(commander.status().flight_time_ms, 0U);

    input.now = 10000200U;
    input.landed = false;
    commander.tick(input);
    EXPECT_EQ(commander.status().flight_time_ms, 0U);

    input.now = 11000200U;
    commander.tick(input);
    EXPECT_EQ(commander.status().flight_time_ms, 1000U);

    ASSERT_TRUE(commander.request_auto_land(true));
    input.now = 12000200U;
    input.landed = true;
    commander.tick(input);
    EXPECT_FALSE(commander.armed().armed);
    EXPECT_EQ(commander.status().flight_time_ms, 2000U);

    input.now = 15000200U;
    commander.tick(input);
    EXPECT_EQ(commander.status().flight_time_ms, 2000U);
}

TEST(Commander, NewFlightResetsPreservedFlightTime)
{
    Commander commander;
    ASSERT_TRUE(commander.arm(healthy_result(), 10U));

    FailsafeInput input{};
    input.now = 100U;
    input.land_detected_valid = true;
    input.landed = true;
    commander.tick(input);
    input.now = 1100U;
    input.landed = false;
    commander.tick(input);
    ASSERT_TRUE(commander.request_auto_land(true));
    input.now = 2100U;
    input.landed = true;
    commander.tick(input);
    EXPECT_FALSE(commander.armed().armed);
    EXPECT_EQ(commander.status().flight_time_ms, 1U);

    ASSERT_TRUE(commander.arm(healthy_result(), 3000U));
    input.now = 3100U;
    input.landed = true;
    commander.tick(input);
    input.now = 4100U;
    input.landed = false;
    commander.tick(input);
    EXPECT_EQ(commander.status().flight_time_ms, 0U);
    input.now = 5100U;
    commander.tick(input);
    EXPECT_EQ(commander.status().flight_time_ms, 1U);
}

TEST(Commander, AutoTakeoffRequiresExplicitRequestAndEntersAltitudeHold)
{
    Commander commander;
    ASSERT_TRUE(commander.arm(healthy_result(), 10U));

    EXPECT_FALSE(commander.request_auto_takeoff(false));
    EXPECT_EQ(commander.status().nav_state, shahbaz::msg::NavState::Manual);
    EXPECT_TRUE(commander.request_auto_takeoff(true));
    EXPECT_EQ(commander.status().nav_state, shahbaz::msg::NavState::AltitudeHold);
}

TEST(Commander, LedReflectsApplicationLinkAndFailsafeNotRssiThreshold)
{
    Commander commander;
    shahbaz::msg::LinkStatus link{};
    link.timestamp = 100U;
    link.timestamp_sample = 90U;
    link.signal_quality = shahbaz::msg::SignalQuality::Critical;
    link.valid = true;
    link.connected = true;
    link.heartbeat_valid = true;

    commander.update_led(link, 110U);
    EXPECT_TRUE(commander.led_control().valid);
    EXPECT_TRUE(commander.led_control().green_on);
    EXPECT_FALSE(commander.led_control().red_blink);

    ASSERT_TRUE(commander.arm(healthy_result(), 115U));
    FailsafeInput input{};
    input.now = 120U;
    input.imu_valid = false;
    commander.tick(input);
    commander.update_led(link, 130U);
    EXPECT_FALSE(commander.led_control().green_on);
    EXPECT_TRUE(commander.led_control().red_blink);
}

TEST(Commander, ArmRequiresHealthAndRejectsDuplicateArm)
{
    Commander commander;
    HealthResult unhealthy{};
    unhealthy.failures = ImuInvalid;
    EXPECT_FALSE(commander.arm(unhealthy, 10U));
    EXPECT_FALSE(commander.armed().armed);
    EXPECT_FALSE(commander.status().pre_flight_checks_pass);

    EXPECT_TRUE(commander.arm(healthy_result(), 20U));
    EXPECT_FALSE(commander.arm(healthy_result(), 30U));
}

TEST(Commander, ActuatorOutputFaultIsLatchedAndClearsOnlyAfterDisarm)
{
    Commander commander;
    ASSERT_TRUE(commander.arm(healthy_result(), 10U));

    shahbaz::msg::ActuatorOutputStatus fault{};
    fault.timestamp = 20U;
    fault.timestamp_sample = 19U;
    fault.fault = shahbaz::msg::ActuatorOutputFault::StaleCommand;
    fault.error_count = 1U;
    fault.valid = true;
    commander.handle_actuator_output_status(fault);

    EXPECT_TRUE(commander.status().failsafe);
    EXPECT_TRUE(commander.armed().force_failsafe);

    FailsafeInput input{};
    input.now = 30U;
    commander.tick(input);
    EXPECT_TRUE(commander.status().failsafe);
    EXPECT_TRUE(commander.armed().force_failsafe);

    fault.fault = shahbaz::msg::ActuatorOutputFault::None;
    commander.handle_actuator_output_status(fault);
    EXPECT_TRUE(commander.status().failsafe);

    commander.disarm(40U);
    EXPECT_FALSE(commander.armed().force_failsafe);
    EXPECT_FALSE(commander.status().failsafe);
    EXPECT_EQ(commander.failsafe_state(), FailsafeState::Normal);
}

TEST(CommanderFailsafe, LandAfterTimeoutRemainsLatchedUntilDisarm)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.now = FailsafeMachine::kCommsLossTimeoutUs + 1U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.now = failsafe.hold_start() + FailsafeMachine::kLandingDelayUs;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::LandAfterTimeout);

    input.heartbeat_valid = true;
    input.takeover = true;
    input.fresh_command = true;
    input.now += 1000U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::LandAfterTimeout);

    failsafe.reset();
    EXPECT_EQ(failsafe.state(), FailsafeState::Normal);
}

TEST(CommanderFailsafe, HeartbeatLossUsesStrictThreeSecondBoundaryAndMonotonicHoldClock)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.last_heartbeat = 1'000'000U;
    input.heartbeat_valid = false;
    input.now = input.last_heartbeat + FailsafeMachine::kCommsLossTimeoutUs;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::Normal);

    ++input.now;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);
    const auto hold_start = failsafe.hold_start();
    EXPECT_EQ(hold_start, input.now);

    // A backwards clock observation must not shorten the hold or trigger landing.
    input.now = hold_start - 1U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);
    EXPECT_EQ(failsafe.hold_start(), hold_start);

    input.now = hold_start + FailsafeMachine::kLandingDelayUs - 1U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);
    ++input.now;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::LandAfterTimeout);
}

TEST(CommanderFailsafe, RecoveryCannotProceedWithoutFreshHeartbeat)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.now = FailsafeMachine::kCommsLossTimeoutUs + 1U;
    ASSERT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.now += 10'000U;
    input.heartbeat_valid = false;
    input.takeover = true;
    input.fresh_command = true;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.heartbeat_valid = true;
    input.takeover = false;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.takeover = true;
    input.fresh_command = false;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);

    input.fresh_command = true;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::Normal);
}

TEST(Commander, LandingRequiresFreshConfirmedLandDetectorSample)
{
    Commander commander;
    ASSERT_TRUE(commander.arm(healthy_result(), 10U));
    ASSERT_TRUE(commander.request_auto_land(true));

    FailsafeInput input{};
    input.now = 20U;
    input.landed = true;
    input.land_detected_valid = false;
    commander.tick(input);
    EXPECT_TRUE(commander.armed().armed);
    EXPECT_EQ(commander.status().nav_state, shahbaz::msg::NavState::Landing);

    input.now = 21U;
    input.land_detected_valid = true;
    commander.tick(input);
    EXPECT_FALSE(commander.armed().armed);
    EXPECT_EQ(commander.status().arming_state, shahbaz::msg::ArmingState::Disarmed);
    EXPECT_EQ(commander.failsafe_state(), FailsafeState::Normal);
}

TEST(Commander, DisarmedVehicleDoesNotEnterFlightFailsafe)
{
    Commander commander;
    FailsafeInput input{};
    input.now = FailsafeMachine::kCommsLossTimeoutUs + 100U;
    commander.tick(input);

    EXPECT_FALSE(commander.status().failsafe);
    EXPECT_EQ(commander.failsafe_state(), FailsafeState::Normal);
    EXPECT_FALSE(commander.armed().armed);
}

TEST(CommanderModule, PublishesHealthArmFailsafeAndTofHandoff)
{
    using namespace shahbaz;
    HostMutex queue_mutex;
    HostMutex data_mutex;
    HostMutex callback_mutex;
    WorkQueue queue(queue_mutex);
    FakeClock clock;
    clock.advance_us(1000000U);

    Topic<msg::SensorCombined> imu(msg::TopicId::SensorCombined, data_mutex, callback_mutex);
    Topic<msg::VehicleAirData> air(msg::TopicId::VehicleAirData, data_mutex, callback_mutex);
    Topic<msg::DistanceSensor> tof(msg::TopicId::DistanceSensor, data_mutex, callback_mutex);
    Topic<msg::VehicleAttitude> attitude(msg::TopicId::VehicleAttitude, data_mutex, callback_mutex);
    Topic<msg::VehicleLocalPosition> position(msg::TopicId::VehicleLocalPosition, data_mutex, callback_mutex);
    Topic<msg::LinkStatus> link(msg::TopicId::LinkStatus, data_mutex, callback_mutex);
    Topic<msg::VehicleLandDetected> land(msg::TopicId::VehicleLandDetected, data_mutex, callback_mutex);
    Topic<msg::ManualControlSetpoint> manual(msg::TopicId::ManualControlSetpoint, data_mutex, callback_mutex);
    Topic<msg::VehicleCommand> command(msg::TopicId::VehicleCommand, data_mutex, callback_mutex);
    Topic<msg::ActuatorOutputStatus> actuator(msg::TopicId::ActuatorOutputStatus, data_mutex, callback_mutex);
    Topic<msg::VehicleStatus> status(msg::TopicId::VehicleStatus, data_mutex, callback_mutex);
    Topic<msg::ActuatorArmed> armed(msg::TopicId::ActuatorArmed, data_mutex, callback_mutex);
    Topic<msg::LedControl> led(msg::TopicId::LedControl, data_mutex, callback_mutex);
    Topic<msg::FailsafeFlags> flags(msg::TopicId::FailsafeFlags, data_mutex, callback_mutex);

    CommanderModule module(
        queue, &commander_fake_now, &clock, imu, air, tof, attitude,
        position, link, land, manual, command, actuator,
        status, armed, led, flags);
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), middleware::work_queue::WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    const std::uint64_t now = clock.now();
    msg::SensorCombined imu_msg{};
    imu_msg.timestamp = now;
    imu_msg.timestamp_sample = now;
    imu_msg.valid_flags = 0x03U;
    imu_msg.valid = true;
    imu_msg.gyro_rad[0U] = 0.0F;
    imu_msg.gyro_rad[1U] = 0.0F;
    imu_msg.gyro_rad[2U] = 0.0F;
    imu_msg.accel_m_s2[0U] = 0.0F;
    imu_msg.accel_m_s2[1U] = 0.0F;
    imu_msg.accel_m_s2[2U] = -9.81F;

    msg::VehicleAirData air_msg{};
    air_msg.timestamp = now;
    air_msg.timestamp_sample = now;
    air_msg.baro_alt_rel_m = 0.0F;
    air_msg.pressure_pa = 101325.0F;
    air_msg.temperature_c = 20.0F;
    air_msg.valid = true;

    msg::DistanceSensor tof_msg{};
    tof_msg.timestamp = now;
    tof_msg.timestamp_sample = now;
    tof_msg.current_distance_m = 1.0F;
    tof_msg.min_distance_m = 0.03F;
    tof_msg.max_distance_m = 2.0F;
    tof_msg.signal_quality = 90U;
    tof_msg.range_status = 0U;
    tof_msg.valid = true;

    msg::VehicleAttitude attitude_msg{};
    attitude_msg.timestamp = now;
    attitude_msg.timestamp_sample = now;
    attitude_msg.q[0U] = 1.0F;
    attitude_msg.q[1U] = 0.0F;
    attitude_msg.q[2U] = 0.0F;
    attitude_msg.q[3U] = 0.0F;
    attitude_msg.valid = true;

    msg::VehicleLocalPosition position_msg{};
    position_msg.timestamp = now;
    position_msg.timestamp_sample = now;
    position_msg.z_m = 0.0F;
    position_msg.vz_m_s = 0.0F;
    position_msg.z_valid = true;
    position_msg.vz_valid = true;
    position_msg.valid = true;

    msg::LinkStatus link_msg{};
    link_msg.timestamp = now;
    link_msg.timestamp_sample = now;
    link_msg.active_client_id = 7U;
    link_msg.control_lease_generation = 1U;
    link_msg.connected = true;
    link_msg.heartbeat_valid = true;
    link_msg.signal_quality = msg::SignalQuality::Critical;
    link_msg.valid = true;

    msg::VehicleLandDetected land_msg{};
    land_msg.timestamp = now;
    land_msg.timestamp_sample = now;
    land_msg.landed = true;
    land_msg.valid = true;

    msg::ManualControlSetpoint manual_msg{};
    manual_msg.timestamp = now;
    manual_msg.timestamp_sample = now;
    manual_msg.roll = 0.0F;
    manual_msg.pitch = 0.0F;
    manual_msg.yaw = 0.0F;
    manual_msg.throttle = 0.5F;
    manual_msg.seq = 1U;
    manual_msg.valid = true;

    msg::VehicleCommand command_msg{};
    command_msg.timestamp = now;
    command_msg.timestamp_sample = now;
    command_msg.command = msg::VehicleCommandId::Arm;
    command_msg.sequence = 10U;
    command_msg.source_client_id = 7U;
    command_msg.valid = true;

    (void)imu.publish(imu_msg);
    (void)air.publish(air_msg);
    (void)tof.publish(tof_msg);
    (void)attitude.publish(attitude_msg);
    (void)position.publish(position_msg);
    (void)link.publish(link_msg);
    (void)land.publish(land_msg);
    (void)manual.publish(manual_msg);
    (void)command.publish(command_msg);
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.last_update_valid());

    msg::ActuatorArmed armed_out{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(armed.copy(armed_out, generation), middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(armed_out.armed);

    msg::VehicleStatus status_out{};
    ASSERT_EQ(status.copy(status_out, generation), middleware::uorb::TopicStatus::Ok);
    EXPECT_EQ(status_out.arming_state, msg::ArmingState::Armed);

    msg::LedControl led_out{};
    ASSERT_EQ(led.copy(led_out, generation), middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(led_out.green_on);
    EXPECT_FALSE(led_out.red_blink); // Critical RSSI alone is not a landing trigger.

    msg::FailsafeFlags flags_out{};
    ASSERT_EQ(flags.copy(flags_out, generation), middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(flags_out.sensor_failure);
    EXPECT_FALSE(flags_out.link_lost);
    EXPECT_EQ(flags_out.reason, msg::FailsafeReason::None);

    // The same client ID may reconnect with a new per-session command
    // sequence space. The accepted takeover transition must reset replay
    // tracking before a low sequence number is accepted.
    clock.advance_us(10000U);
    std::uint64_t takeover_now = clock.now();
    link_msg.timestamp = link_msg.timestamp_sample = takeover_now;
    link_msg.active_client_id = 0U;
    link_msg.awaiting_takeover = true;
    link_msg.connected = false;
    link_msg.heartbeat_valid = false;
    (void)link.publish(link_msg);
    ASSERT_TRUE(queue.run_one(clock.now()));

    clock.advance_us(10000U);
    takeover_now = clock.now();
    link_msg.timestamp = link_msg.timestamp_sample = takeover_now;
    link_msg.active_client_id = 7U;
    link_msg.control_lease_generation = 2U;
    link_msg.awaiting_takeover = false;
    link_msg.connected = true;
    link_msg.heartbeat_valid = true;
    command_msg.timestamp = command_msg.timestamp_sample = takeover_now;
    command_msg.command = msg::VehicleCommandId::Disarm;
    command_msg.sequence = 1U;
    (void)link.publish(link_msg);
    (void)command.publish(command_msg);
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_EQ(armed.copy(armed_out, generation), middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(armed_out.armed);

    clock.advance_us(10000U);
    takeover_now = clock.now();
    link_msg.timestamp = link_msg.timestamp_sample = takeover_now;
    command_msg.timestamp = command_msg.timestamp_sample = takeover_now;
    command_msg.command = msg::VehicleCommandId::Arm;
    command_msg.sequence = 2U;
    (void)link.publish(link_msg);
    (void)command.publish(command_msg);
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_EQ(armed.copy(armed_out, generation), middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(armed_out.armed);

    // Keep IMU, attitude, position, link and land detector fresh while the
    // barometer has failed and the last ToF sample ages out.
    clock.advance_us(300001U);
    const std::uint64_t next = clock.now();
    imu_msg.timestamp = imu_msg.timestamp_sample = next;
    attitude_msg.timestamp = attitude_msg.timestamp_sample = next;
    position_msg.timestamp = position_msg.timestamp_sample = next;
    link_msg.timestamp = link_msg.timestamp_sample = next;
    land_msg.timestamp = land_msg.timestamp_sample = next;
    land_msg.landed = false;
    air_msg.timestamp = air_msg.timestamp_sample = next;
    air_msg.valid = false;

    (void)imu.publish(imu_msg);
    (void)air.publish(air_msg);
    (void)attitude.publish(attitude_msg);
    (void)position.publish(position_msg);
    (void)link.publish(link_msg);
    (void)land.publish(land_msg);
    ASSERT_TRUE(queue.run_one(clock.now()));

    ASSERT_EQ(flags.copy(flags_out, generation), middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(flags_out.sensor_failure);
    EXPECT_EQ(flags_out.reason, msg::FailsafeReason::BarometerFailure);
    EXPECT_TRUE(flags_out.emergency_descent);
    EXPECT_FALSE(flags_out.tof_final_land);
    EXPECT_FLOAT_EQ(flags_out.vertical_speed_setpoint_m_s, 0.3F);

    // A fresh valid ToF sample advances the same barometer-failure path to
    // the final-landing handoff and publishes the measured range.
    clock.advance_us(20000U);
    const std::uint64_t final_now = clock.now();
    tof_msg.timestamp = tof_msg.timestamp_sample = final_now;
    (void)tof.publish(tof_msg);
    ASSERT_TRUE(queue.run_one(clock.now()));

    ASSERT_EQ(flags.copy(flags_out, generation), middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(flags_out.emergency_descent);
    EXPECT_TRUE(flags_out.tof_final_land);
    EXPECT_FLOAT_EQ(flags_out.tof_distance_m, 1.0F);

    EXPECT_EQ(module.stop(), middleware::work_queue::WorkQueueStatus::Ok);
}
