#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "shahbaz/pid/PID.hpp"

TEST(PID, UsesProportionalIntegralAndDerivativeOnMeasurement)
{
    shahbaz::pid::PID::Config config{};
    config.kp = 2.0F;
    config.ki = 1.0F;
    config.kd = 0.5F;
    config.integral_min = -10.0F;
    config.integral_max = 10.0F;
    config.output_min = -20.0F;
    config.output_max = 20.0F;

    shahbaz::pid::PID pid{config};
    EXPECT_FLOAT_EQ(pid.update(1.0F, 0.0F, 0.1F), 2.1F);
    EXPECT_NEAR(pid.update(1.0F, 0.1F, 0.1F), 1.49F, 1.0e-5F);
}

TEST(PID, RejectsInvalidConfigurationWithoutChangingAcceptedConfiguration)
{
    shahbaz::pid::PID::Config config{};
    config.kp = 2.0F;
    shahbaz::pid::PID pid{config};

    EXPECT_FLOAT_EQ(pid.update(0.5F, 0.0F, 0.01F), 1.0F);

    auto invalid = config;
    invalid.output_min = 2.0F;
    invalid.output_max = -2.0F;
    EXPECT_FALSE(pid.configure(invalid));
    EXPECT_FLOAT_EQ(pid.update(0.5F, 0.0F, 0.01F), 1.0F);

    invalid = config;
    invalid.derivative_tau_s = -1.0F;
    EXPECT_FALSE(pid.configure(invalid));

    invalid = config;
    invalid.kd = NAN;
    EXPECT_FALSE(pid.configure(invalid));
    EXPECT_FLOAT_EQ(pid.update(0.5F, 0.0F, 0.01F), 1.0F);
}

TEST(PID, ConditionalIntegrationStopsWindupAndAllowsRecovery)
{
    shahbaz::pid::PID::Config config{};
    config.kp = 0.1F;
    config.ki = 9.0F;
    config.integral_min = -100.0F;
    config.integral_max = 100.0F;
    config.output_min = -1.0F;
    config.output_max = 1.0F;

    shahbaz::pid::PID pid{config};
    for (int i = 0; i < 100; ++i) {
        (void)pid.update(0.8F, 0.0F, 0.1F);
    }
    EXPECT_NEAR(pid.integral(), 0.72F, 1.0e-6F);
    EXPECT_NEAR(pid.output(), 0.8F, 1.0e-6F);

    (void)pid.update(-0.8F, 0.0F, 0.1F);
    EXPECT_NEAR(pid.integral(), 0.0F, 1.0e-6F);
}

TEST(PID, InvalidSamplesPreserveIntegralDerivativeHistoryAndOutput)
{
    shahbaz::pid::PID::Config config{};
    config.kp = 1.0F;
    config.ki = 0.5F;
    config.kd = 0.25F;
    config.derivative_tau_s = 0.02F;
    shahbaz::pid::PID pid{config};

    (void)pid.update(1.0F, 0.0F, 0.01F);
    const float before_output = pid.update(1.0F, 0.1F, 0.01F);
    const float before_integral = pid.integral();

    EXPECT_FLOAT_EQ(pid.update(NAN, 0.0F, 0.01F), before_output);
    EXPECT_FLOAT_EQ(pid.update(1.0F, INFINITY, 0.01F), before_output);
    EXPECT_FLOAT_EQ(pid.update(1.0F, 0.2F, 0.0F), before_output);
    EXPECT_FLOAT_EQ(pid.update(1.0F, 0.2F, -0.01F), before_output);
    EXPECT_FLOAT_EQ(pid.integral(), before_integral);

    const float after_invalid = pid.update(1.0F, 0.2F, 0.01F);
    EXPECT_TRUE(std::isfinite(after_invalid));
}

TEST(PID, ResetClearsIntegralDerivativeHistoryAndReturnsNeutralOutput)
{
    shahbaz::pid::PID::Config config{};
    config.ki = 1.0F;
    config.kd = 1.0F;
    shahbaz::pid::PID pid{config};
    (void)pid.update(1.0F, 0.0F, 0.1F);
    EXPECT_GT(pid.integral(), 0.0F);
    (void)pid.update(1.0F, 1.0F, 0.1F); // Establish derivative history.

    pid.reset();
    EXPECT_FLOAT_EQ(pid.integral(), 0.0F);
    EXPECT_FLOAT_EQ(pid.output(), 0.0F);
    EXPECT_FLOAT_EQ(pid.update(0.0F, 0.0F, 0.1F), 0.0F);
}

TEST(PID, FiniteExtremeSamplesRemainBounded)
{
    shahbaz::pid::PID::Config config{};
    config.kp = std::numeric_limits<float>::max();
    config.output_min = -0.75F;
    config.output_max = 0.75F;
    shahbaz::pid::PID pid{config};

    const float output = pid.update(
        std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max(), 0.01F);
    EXPECT_FLOAT_EQ(output, 0.75F);
    EXPECT_TRUE(std::isfinite(output));
}

TEST(RateControl, ComputesProportionalIntegralDerivativeAndFeedForward)
{
    shahbaz::pid::RateConfig config{};
    config.kp = {1.0F, 2.0F, 0.0F};
    config.ki = {0.0F, 0.0F, 0.0F};
    config.kd = {1.0F, 0.0F, 0.0F};
    config.kff = {0.5F, 0.0F, 1.0F};
    config.max_rate_error = 10.0F;
    config.max_torque = 1.0F;

    shahbaz::pid::RateControl rate{config};
    const auto output = rate.update(
        {1.0F, 1.0F, 0.5F},
        {0.0F, 0.5F, 0.0F},
        {0.5F, 0.0F, 0.0F},
        0.01F, false);

    EXPECT_FLOAT_EQ(output.x, 1.0F); // 1.0 - 0.5 + 0.5
    EXPECT_FLOAT_EQ(output.y, 1.0F); // 2.0 * 0.5
    EXPECT_FLOAT_EQ(output.z, 0.5F); // feed-forward only
}

TEST(RateControl, HonorsDirectionalAllocatorSaturationAndLandedReset)
{
    shahbaz::pid::RateConfig config{};
    config.kp = {1.0F, 0.0F, 0.0F};
    config.ki = {1.0F, 1.0F, 1.0F};
    config.kd = {1.0F, 0.0F, 0.0F};
    config.max_rate_error = 10.0F;
    config.max_torque = 1.0F;

    shahbaz::pid::RateControl rate{config};
    shahbaz::pid::Saturation saturation{};
    saturation.positive[0] = true;

    const auto output = rate.update(
        {1.0F, 1.0F, 0.0F}, {0.0F, 0.0F, 0.0F},
        {0.5F, 0.0F, 0.0F}, 0.1F, false, saturation);

    EXPECT_FLOAT_EQ(rate.integral().x, 0.0F);
    EXPECT_GT(rate.integral().y, 0.0F);
    EXPECT_NEAR(output.x, 0.5F, 1.0e-6F);

    (void)rate.update(
        {1.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F},
        {0.0F, 0.0F, 0.0F}, 0.1F, true);
    EXPECT_FLOAT_EQ(rate.integral().x, 0.0F);
    EXPECT_FLOAT_EQ(rate.integral().y, 0.0F);
    EXPECT_FLOAT_EQ(rate.integral().z, 0.0F);
}

TEST(RateControl, LocalTorqueClampPreventsWindupAndAllowsUnwinding)
{
    shahbaz::pid::RateConfig config{};
    config.kp = {0.1F, 0.0F, 0.0F};
    config.ki = {1.0F, 0.0F, 0.0F};
    config.max_rate_error = 10.0F;
    config.max_torque = 0.2F;

    shahbaz::pid::RateControl rate{config};
    (void)rate.update({1.0F, 0.0F, 0.0F}, {}, {}, 0.1F, false);
    (void)rate.update({1.0F, 0.0F, 0.0F}, {}, {}, 0.1F, false);
    const auto saturated = rate.update({1.0F, 0.0F, 0.0F}, {}, {}, 0.1F, false);

    EXPECT_NEAR(rate.integral().x, 0.09F, 1.0e-6F);
    EXPECT_NEAR(saturated.x, 0.19F, 1.0e-6F);

    const auto unwinding = rate.update({-1.0F, 0.0F, 0.0F}, {}, {}, 0.1F, false);
    EXPECT_NEAR(rate.integral().x, 0.0F, 1.0e-6F);
    EXPECT_NEAR(unwinding.x, -0.1F, 1.0e-6F);
}

TEST(RateControl, RejectsInvalidConfigurationAndInputsWithoutPoisoningState)
{
    shahbaz::pid::RateConfig config{};
    config.ki = {1.0F, 1.0F, 1.0F};
    shahbaz::pid::RateControl rate{config};

    (void)rate.update({1.0F, 1.0F, 1.0F}, {}, {}, 0.1F, false);
    const auto before = rate.integral();

    auto invalid = config;
    invalid.max_rate_error = 0.0F;
    EXPECT_FALSE(rate.configure(invalid));
    invalid = config;
    invalid.kp.x = NAN;
    EXPECT_FALSE(rate.configure(invalid));
    invalid = config;
    invalid.max_torque = INFINITY;
    EXPECT_FALSE(rate.configure(invalid));

    (void)rate.update({NAN, 0.0F, 0.0F}, {}, {}, 0.1F, false);
    (void)rate.update({1.0F, 0.0F, 0.0F}, {}, {}, 0.0F, false);
    EXPECT_FLOAT_EQ(rate.integral().x, before.x);
    EXPECT_FLOAT_EQ(rate.integral().y, before.y);
    EXPECT_FLOAT_EQ(rate.integral().z, before.z);

    const auto output = rate.update(
        {std::numeric_limits<float>::max(), 0.0F, 0.0F},
        {-std::numeric_limits<float>::max(), 0.0F, 0.0F},
        {}, 0.01F, false);
    EXPECT_TRUE(output.is_finite());
    EXPECT_LE(std::fabs(output.x), config.max_torque);
}

TEST(RateControl, ConfiguredRateLimitsRemainIndependentPerAxis)
{
    shahbaz::pid::RateConfig config{};
    config.kp = {1.0F, 2.0F, 3.0F};
    config.max_rate_error = 100.0F;
    config.max_torque = 0.5F;

    shahbaz::pid::RateControl rate{config};
    const auto output = rate.update({1.0F, 1.0F, 1.0F}, {}, {}, 0.01F, false);
    EXPECT_FLOAT_EQ(output.x, 0.5F);
    EXPECT_FLOAT_EQ(output.y, 0.5F);
    EXPECT_FLOAT_EQ(output.z, 0.5F);
}
