#include <gtest/gtest.h>

#include "shahbaz/modules/commander/HealthChecks.hpp"

namespace {

using namespace shahbaz::modules::commander;

HealthInputs healthy_inputs(const std::uint64_t now_us = 1000U)
{
    HealthInputs input{};
    input.imu.valid = true;
    input.imu.timestamp_sample = now_us;
    input.air.valid = true;
    input.air.timestamp_sample = now_us;
    input.tof.valid = true;
    input.tof.timestamp_sample = now_us;
    input.attitude.valid = true;
    input.attitude.timestamp_sample = now_us;
    input.position.z_valid = true;
    input.position.vz_valid = true;
    input.position.timestamp_sample = now_us;
    input.link.valid = true;
    input.link.connected = true;
    input.link.heartbeat_valid = true;
    input.link.timestamp = now_us;
    input.link.timestamp_sample = now_us;
    return input;
}

} // namespace

TEST(HealthChecks, RequiresEveryFlightSensorEstimatorAndApplicationHeartbeat)
{
    HealthInputs input = healthy_inputs();
    const HealthChecks checks{};

    EXPECT_TRUE(checks.evaluate(input, 1000U).can_arm());

    input.imu.valid = false;
    EXPECT_NE(checks.evaluate(input, 1000U).failures & ImuInvalid, 0U);

    input = healthy_inputs();
    input.air.valid = false;
    EXPECT_NE(checks.evaluate(input, 1000U).failures & BarometerInvalid, 0U);

    input = healthy_inputs();
    input.tof.valid = false;
    EXPECT_NE(checks.evaluate(input, 1000U).failures & TofInvalid, 0U);

    input = healthy_inputs();
    input.attitude.valid = false;
    EXPECT_NE(checks.evaluate(input, 1000U).failures & AttitudeInvalid, 0U);

    input = healthy_inputs();
    input.position.z_valid = false;
    EXPECT_NE(
        checks.evaluate(input, 1000U).failures & VerticalEstimateInvalid, 0U);

    input = healthy_inputs();
    input.position.vz_valid = false;
    EXPECT_NE(
        checks.evaluate(input, 1000U).failures & VerticalEstimateInvalid, 0U);
}

TEST(HealthChecks, WifiAssociationWithoutApplicationHeartbeatFails)
{
    HealthInputs input = healthy_inputs();
    input.link.connected = false;
    input.link.heartbeat_valid = false;

    const HealthResult result = HealthChecks{}.evaluate(input, 1000U);
    EXPECT_FALSE(result.can_arm());
    EXPECT_NE(result.failures & LinkUnauthenticated, 0U);
    EXPECT_NE(result.failures & HeartbeatMissing, 0U);
}

TEST(HealthChecks, RejectsStaleAndFutureSensorSamples)
{
    HealthInputs input = healthy_inputs(300000U);
    input.imu.timestamp_sample = 1U;
    const auto stale_imu = HealthChecks{}.evaluate(input, 300000U).failures;
    EXPECT_NE(stale_imu & StaleData, 0U);
    EXPECT_NE(stale_imu & ImuStale, 0U);

    input = healthy_inputs(300000U);
    input.tof.timestamp_sample = 300001U;
    const auto future_tof = HealthChecks{}.evaluate(input, 300000U).failures;
    EXPECT_NE(future_tof & StaleData, 0U);
    EXPECT_NE(future_tof & TofStale, 0U);
}

TEST(HealthChecks, RejectsStaleOrFutureLinkSnapshot)
{
    HealthInputs input = healthy_inputs(300000U);
    input.link.timestamp = 1U;
    const auto stale_link = HealthChecks{}.evaluate(input, 300000U).failures;
    EXPECT_NE(stale_link & StaleData, 0U);
    EXPECT_NE(stale_link & LinkStale, 0U);

    input = healthy_inputs(300000U);
    input.link.timestamp_sample = 300001U;
    const auto future_heartbeat =
        HealthChecks{}.evaluate(input, 300000U).failures;
    EXPECT_NE(future_heartbeat & StaleData, 0U);
    EXPECT_NE(future_heartbeat & LinkStale, 0U);
}

TEST(HealthChecks, RejectsZeroMonotonicTime)
{
    HealthInputs input = healthy_inputs(0U);
    const HealthResult result = HealthChecks{}.evaluate(input, 0U);
    EXPECT_FALSE(result.can_arm());
    EXPECT_NE(result.failures & StaleData, 0U);
}
