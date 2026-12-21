#include <cmath>
#include <gtest/gtest.h>
#include "shahbaz/pid/PID.hpp"

TEST(PID, UsesProportionalIntegralAndDerivativeOnMeasurement)
{
    shahbaz::pid::PID::Config c{}; c.kp=2;c.ki=1;c.kd=0.5F;c.integral_min=-10;c.integral_max=10;c.output_min=-20;c.output_max=20;
    shahbaz::pid::PID pid{c}; EXPECT_FLOAT_EQ(pid.update(1,0,0.1F),2.1F);
    EXPECT_NEAR(pid.update(1,0.1F,0.1F),1.49F,1e-5F);
}
TEST(PID, SaturationStopsWindupAndInvalidTimePreservesState)
{
    shahbaz::pid::PID::Config c{};c.ki=10;c.integral_min=-100;c.integral_max=100;c.output_min=-1;c.output_max=1;
    shahbaz::pid::PID pid{c};for(int i=0;i<100;++i)(void)pid.update(1,0,0.1F);
    EXPECT_LE(pid.integral(),1.1F);const float before=pid.integral();(void)pid.update(NAN,0,0.1F);EXPECT_FLOAT_EQ(pid.integral(),before);
}
TEST(RateControl, ComputesFeedForwardStopsLandedAndHonorsDirectionalSaturation)
{
    shahbaz::pid::RateConfig c{};c.kp={1,0,0};c.ki={1,1,1};c.kd={1,0,0};c.kff={0,0,0};c.max_rate_error=10;
    shahbaz::pid::RateControl rate{c};shahbaz::pid::Saturation sat{};sat.positive[0]=true;
    auto out=rate.update({1,1,0},{0,0,0},{0.5F,0,0},0.1F,false,sat);
    EXPECT_FLOAT_EQ(rate.integral().x,0);EXPECT_GT(rate.integral().y,0);EXPECT_FLOAT_EQ(out.x,0.5F);
    (void)rate.update({1,0,0},{0,0,0},{0,0,0},0.1F,true);EXPECT_FLOAT_EQ(rate.integral().x,0);EXPECT_FLOAT_EQ(rate.integral().y,0);
    const auto invalid=rate.update({NAN,0,0},{0,0,0},{0,0,0},0.0F,false);EXPECT_FLOAT_EQ(invalid.norm(),0);
}
