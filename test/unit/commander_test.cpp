#include <gtest/gtest.h>

#include "shahbaz/modules/commander/Commander.hpp"

using namespace shahbaz::modules::commander;

TEST(CommanderFailsafe, CommsLossHoldsThenRequestsLanding)
{
    FailsafeMachine failsafe;
    FailsafeInput input{};
    input.now = 3000000U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::Normal);
    input.now = 3000001U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);
    const auto entered = failsafe.hold_start();
    input.now = entered + 299999999U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::CommsLostHold);
    input.now = entered + 300000000U;
    EXPECT_EQ(failsafe.update(input).state, FailsafeState::LandAfterTimeout);
}

TEST(CommanderFailsafe, SensorFailureUsesFreshTofOnly)
{
    FailsafeMachine baro;
    FailsafeInput input{};
    input.baro_valid = false;
    input.tof_valid = false;
    EXPECT_EQ(baro.update(input).state, FailsafeState::CriticalUndefined);

    FailsafeMachine descend;
    input.tof_valid = true;
    input.tof_distance_m = 1.0F;
    input.tof_sample_time = 100U;
    input.now = 100U;
    const auto output = descend.update(input);
    EXPECT_EQ(output.state, FailsafeState::TofFinalLand);
    EXPECT_TRUE(output.tof_used);
    input.tof_sample_time = 0U;
    input.now = 300000U;
    EXPECT_FALSE(descend.update(input).tof_used);
}

TEST(Commander, ExplicitLandingDisarmsAndRecordsFlightTime)
{
    Commander commander;
    HealthResult healthy{};
    ASSERT_TRUE(commander.arm(healthy, 10U));
    FailsafeInput flight{};
    flight.now = 100U;
    flight.landed = true;
    commander.tick(flight);
    flight.now = 200U;
    flight.landed = false;
    commander.tick(flight);
    flight.now = 1200U;
    commander.tick(flight);
    EXPECT_EQ(commander.status().flight_time_ms, 1U);
    ASSERT_TRUE(commander.request_auto_land(true));
    flight.now = 2200U;
    flight.landed = true;
    commander.tick(flight);
    EXPECT_FALSE(commander.armed().armed);
    EXPECT_EQ(commander.status().flight_time_ms, 2U);
}

TEST(Commander, ActuatorOutputFaultIsLatchedAndRequestsFailsafe)
{
    Commander commander;
    HealthResult healthy{};
    ASSERT_TRUE(commander.arm(healthy, 10U));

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
}


TEST(CommanderFailsafe, AcceptedTakeoverReturnsNavStateToManual)
{
    Commander commander;
    HealthResult healthy{};
    ASSERT_TRUE(commander.arm(healthy, 10U));

    FailsafeInput input{};
    input.now = 3000001U;
    commander.tick(input);
    ASSERT_EQ(commander.failsafe_state(), FailsafeState::CommsLostHold);
    ASSERT_EQ(commander.status().nav_state, shahbaz::msg::NavState::CommsLostHold);

    input.now += 1000U;
    input.heartbeat_valid = true;
    input.takeover = true;
    input.fresh_command = true;
    commander.tick(input);
    EXPECT_EQ(commander.failsafe_state(), FailsafeState::Normal);
    EXPECT_FALSE(commander.status().failsafe);
    EXPECT_EQ(commander.status().nav_state, shahbaz::msg::NavState::Manual);
}
