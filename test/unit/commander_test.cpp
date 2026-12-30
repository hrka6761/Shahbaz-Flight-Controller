#include <gtest/gtest.h>

#include "shahbaz/modules/commander/Commander.hpp"

using namespace shahbaz::modules::commander;

namespace {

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
