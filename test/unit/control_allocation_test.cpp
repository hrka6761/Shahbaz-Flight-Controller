#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "shahbaz/control_allocation/Allocator.hpp"

namespace {
using shahbaz::control_allocation::AllocationLimitReason;
using shahbaz::control_allocation::AllocationMatrix;
using shahbaz::control_allocation::ControlDemand;
using shahbaz::control_allocation::QuadAllocator;
}

TEST(ControlAllocation, PureThrustAndIndividualAxisCommandsUseQuadXMap)
{
    QuadAllocator allocator;

    const auto zero = allocator.allocate({0.0F, 0.0F, 0.0F, 0.0F});
    ASSERT_TRUE(zero.valid);
    for (float motor : zero.motor) {
        EXPECT_FLOAT_EQ(motor, 0.0F);
    }

    const auto thrust = allocator.allocate({0.0F, 0.0F, 0.0F, 0.4F});
    ASSERT_TRUE(thrust.valid);
    for (float motor : thrust.motor) {
        EXPECT_FLOAT_EQ(motor, 0.4F);
    }
    EXPECT_FLOAT_EQ(thrust.achieved_thrust, 0.4F);

    const auto roll = allocator.allocate({0.1F, 0.0F, 0.0F, 0.5F});
    ASSERT_TRUE(roll.valid);
    EXPECT_NEAR(roll.motor[0], 0.6F, 1.0e-6F);
    EXPECT_NEAR(roll.motor[1], 0.4F, 1.0e-6F);
    EXPECT_NEAR(roll.motor[2], 0.6F, 1.0e-6F);
    EXPECT_NEAR(roll.motor[3], 0.4F, 1.0e-6F);

    const auto pitch = allocator.allocate({0.0F, 0.1F, 0.0F, 0.5F});
    ASSERT_TRUE(pitch.valid);
    EXPECT_NEAR(pitch.motor[0], 0.4F, 1.0e-6F);
    EXPECT_NEAR(pitch.motor[1], 0.4F, 1.0e-6F);
    EXPECT_NEAR(pitch.motor[2], 0.6F, 1.0e-6F);
    EXPECT_NEAR(pitch.motor[3], 0.6F, 1.0e-6F);

    const auto yaw = allocator.allocate({0.0F, 0.0F, 0.1F, 0.5F});
    ASSERT_TRUE(yaw.valid);
    EXPECT_NEAR(yaw.motor[0], 0.6F, 1.0e-6F);
    EXPECT_NEAR(yaw.motor[1], 0.4F, 1.0e-6F);
    EXPECT_NEAR(yaw.motor[2], 0.4F, 1.0e-6F);
    EXPECT_NEAR(yaw.motor[3], 0.6F, 1.0e-6F);
}

TEST(ControlAllocation, PreservesRollPitchPriorityAndScalesYawFirst)
{
    QuadAllocator allocator;
    const auto result = allocator.allocate({0.8F, 0.8F, 0.8F, 0.95F});

    ASSERT_TRUE(result.valid);
    EXPECT_LT(result.roll_pitch_scale, 1.0F);
    EXPECT_FLOAT_EQ(result.yaw_scale, 0.0F);
    EXPECT_EQ(result.limiting_reason, AllocationLimitReason::RollPitchPriority);
    EXPECT_TRUE(result.saturation_positive[0]);
    EXPECT_TRUE(result.saturation_positive[1]);
    EXPECT_TRUE(result.saturation_positive[2]);
    EXPECT_TRUE(result.saturation_negative[3]);

    for (float motor : result.motor) {
        EXPECT_TRUE(std::isfinite(motor));
        EXPECT_GE(motor, 0.0F);
        EXPECT_LE(motor, 1.0F);
    }
    EXPECT_NEAR(result.motor[0], 0.5F, 1.0e-6F);
    EXPECT_NEAR(result.motor[1], 0.0F, 1.0e-6F);
    EXPECT_NEAR(result.motor[2], 1.0F, 1.0e-6F);
    EXPECT_NEAR(result.motor[3], 0.5F, 1.0e-6F);
}

TEST(ControlAllocation, ShiftsCollectiveIntoAvailableMotorRange)
{
    QuadAllocator allocator;
    const auto shifted_up = allocator.allocate({0.0F, 0.0F, 0.0F, 0.0F});
    ASSERT_TRUE(shifted_up.valid);
    EXPECT_FLOAT_EQ(shifted_up.achieved_thrust, 0.0F);

    // With simultaneous roll/pitch, requested collective can be shifted upward
    // to keep every motor non-negative while preserving roll/pitch authority.
    const auto constrained = allocator.allocate({0.4F, 0.0F, 0.0F, 0.1F});
    ASSERT_TRUE(constrained.valid);
    EXPECT_EQ(constrained.limiting_reason, AllocationLimitReason::ThrustLimit);
    EXPECT_TRUE(constrained.saturation_positive[3]);
    EXPECT_NEAR(constrained.achieved_thrust, 0.4F, 1.0e-6F);
}

TEST(ControlAllocation, RejectsInvalidDemandAndKeepsOutputFailSafe)
{
    QuadAllocator allocator;
    const ControlDemand invalid[] = {
        {NAN, 0.0F, 0.0F, 0.5F},
        {0.0F, INFINITY, 0.0F, 0.5F},
        {0.0F, 0.0F, -INFINITY, 0.5F},
        {0.0F, 0.0F, 0.0F, -0.01F},
        {0.0F, 0.0F, 0.0F, 1.01F}
    };

    for (const auto& demand : invalid) {
        const auto result = allocator.allocate(demand);
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.limiting_reason, AllocationLimitReason::InvalidInput);
        for (float motor : result.motor) {
            EXPECT_FLOAT_EQ(motor, 0.0F);
        }
    }
}

TEST(ControlAllocation, ExtremeFiniteRequestsRemainBounded)
{
    QuadAllocator allocator;
    const float largest = std::numeric_limits<float>::max();
    const auto result = allocator.allocate({largest, -largest, largest, 1.0F});

    ASSERT_TRUE(result.valid);
    for (float motor : result.motor) {
        EXPECT_TRUE(std::isfinite(motor));
        EXPECT_GE(motor, 0.0F);
        EXPECT_LE(motor, 1.0F);
    }
    EXPECT_TRUE(std::isfinite(result.roll_pitch_scale));
    EXPECT_TRUE(std::isfinite(result.yaw_scale));
    EXPECT_TRUE(std::isfinite(result.achieved_thrust));
}

TEST(ControlAllocation, ConfiguredMatrixMustBeFiniteAndHaveIndependentBidirectionalAxes)
{
    QuadAllocator allocator;
    EXPECT_TRUE(allocator.configured());

    auto valid = AllocationMatrix{};
    valid.axis[0] = {1.0F, 1.0F, -1.0F};
    EXPECT_TRUE(allocator.configure(valid));

    auto invalid = valid;
    invalid.axis[0][0] = NAN;
    EXPECT_FALSE(allocator.configure(invalid));
    EXPECT_TRUE(allocator.configured());

    invalid = valid;
    invalid.axis[0] = {1.0F, 1.0F, 1.0F};
    invalid.axis[1] = {1.0F, 1.0F, 1.0F};
    invalid.axis[2] = {1.0F, 1.0F, 1.0F};
    invalid.axis[3] = {1.0F, 1.0F, 1.0F};
    EXPECT_FALSE(allocator.configure(invalid));

    invalid = valid;
    for (auto& row : invalid.axis) {
        row[2] = row[1];
    }
    EXPECT_FALSE(allocator.configure(invalid));

    const auto still_usable = allocator.allocate({0.0F, 0.0F, 0.0F, 0.5F});
    EXPECT_TRUE(still_usable.valid);
}

TEST(ControlAllocation, InvalidConstructorMatrixLeavesAllocatorUnavailable)
{
    AllocationMatrix invalid{};
    for (auto& row : invalid.axis) {
        row[0] = 0.0F;
        row[1] = 0.0F;
        row[2] = 0.0F;
    }

    QuadAllocator allocator{invalid};
    EXPECT_FALSE(allocator.configured());
    const auto result = allocator.allocate({0.0F, 0.0F, 0.0F, 0.5F});
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.limiting_reason, AllocationLimitReason::InvalidMatrix);
}

TEST(ControlAllocation, YawCanRunWhenThereIsHeadroomAndThrustBoundaryIsValid)
{
    QuadAllocator allocator;
    const auto low = allocator.allocate({0.0F, 0.0F, 0.1F, 0.1F});
    ASSERT_TRUE(low.valid);
    EXPECT_FLOAT_EQ(low.yaw_scale, 1.0F);
    EXPECT_EQ(low.limiting_reason, AllocationLimitReason::None);

    const auto high = allocator.allocate({0.0F, 0.0F, 0.1F, 0.95F});
    ASSERT_TRUE(high.valid);
    EXPECT_LT(high.yaw_scale, 1.0F);
    EXPECT_EQ(high.limiting_reason, AllocationLimitReason::YawLimit);
}
