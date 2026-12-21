#include <cmath>
#include <gtest/gtest.h>
#include "shahbaz/control_allocation/Allocator.hpp"

TEST(ControlAllocation, PureThrustAndAxisCommandsUseQuadXMap)
{
    shahbaz::control_allocation::QuadAllocator allocator;
    auto thrust=allocator.allocate({0,0,0,0.4F});ASSERT_TRUE(thrust.valid);for(float u:thrust.motor)EXPECT_FLOAT_EQ(u,0.4F);
    auto roll=allocator.allocate({0.1F,0,0,0.5F});EXPECT_NEAR(roll.motor[0],0.6F,1e-6F);EXPECT_NEAR(roll.motor[1],0.4F,1e-6F);
    auto yaw=allocator.allocate({0,0,0.1F,0.5F});EXPECT_NEAR(yaw.motor[0],0.6F,1e-6F);EXPECT_NEAR(yaw.motor[1],0.4F,1e-6F);
}
TEST(ControlAllocation, DesaturationPreservesRollPitchBeforeYawAndBoundsMotors)
{
    shahbaz::control_allocation::QuadAllocator allocator;
    auto result=allocator.allocate({0.8F,0.8F,0.8F,0.95F});ASSERT_TRUE(result.valid);EXPECT_LT(result.yaw_scale,1.0F);
    for(float u:result.motor){EXPECT_GE(u,0.0F);EXPECT_LE(u,1.0F);EXPECT_TRUE(std::isfinite(u));}
    EXPECT_TRUE(result.saturation_positive[0]||result.saturation_negative[0]||result.yaw_scale<1.0F);
    auto bad=allocator.allocate({NAN,0,0,0.5F});EXPECT_FALSE(bad.valid);
}
TEST(ControlAllocation, MatrixCanBeConfiguredForSymbolicFixtures)
{
    shahbaz::control_allocation::AllocationMatrix matrix{};matrix.axis[0]={1,1,-1};
    shahbaz::control_allocation::QuadAllocator allocator{matrix};auto r=allocator.allocate({0.1F,0.1F,0,0.5F});
    ASSERT_TRUE(r.valid);EXPECT_NEAR(r.motor[0],0.7F,1e-6F);
}
