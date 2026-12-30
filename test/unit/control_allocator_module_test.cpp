#include <cmath>

#include <gtest/gtest.h>

#include "shahbaz/modules/control_allocator/ControlAllocatorModule.hpp"

namespace {
using shahbaz::msg::ActuatorMotors;
using shahbaz::msg::ControlAllocatorStatus;
using shahbaz::msg::ControlLimitReason;
using shahbaz::msg::VehicleThrustSetpoint;
using shahbaz::msg::VehicleTorqueSetpoint;
using shahbaz::control_allocation::QuadAllocator;
using shahbaz::modules::control_allocator::ControlAllocatorModule;

struct Fixtures final {
    VehicleTorqueSetpoint torque{};
    VehicleThrustSetpoint thrust{};
    ActuatorMotors motors{};
    ControlAllocatorStatus status{};

    Fixtures()
    {
        torque.valid = true;
        torque.timestamp_sample = 100U;
        torque.xyz[0] = 0.0F;
        torque.xyz[1] = 0.0F;
        torque.xyz[2] = 0.0F;

        thrust.valid = true;
        thrust.timestamp_sample = 100U;
        thrust.xyz[0] = 0.0F;
        thrust.xyz[1] = 0.0F;
        thrust.xyz[2] = -0.5F;
    }
};
}

TEST(ControlAllocatorModule, EmitsBoundedFreshMotorsAndRejectsStaleInputs)
{
    QuadAllocator allocator;
    ControlAllocatorModule module{allocator, 1.0F, 100U};
    Fixtures f{};

    ASSERT_TRUE(module.update(f.torque, f.thrust, 110U, 0.01F, f.motors, f.status));
    EXPECT_TRUE(f.motors.valid);
    EXPECT_EQ(f.motors.valid_mask, 0x0FU);
    EXPECT_TRUE(f.status.valid);
    EXPECT_NEAR(f.status.achieved_thrust, 0.5F, 1.0e-6F);
    for (float motor : f.motors.control) {
        EXPECT_NEAR(motor, 0.5F, 1.0e-6F);
    }

    f.torque.timestamp_sample = 1U;
    EXPECT_FALSE(module.update(f.torque, f.thrust, 500U, 0.01F, f.motors, f.status));
    EXPECT_FALSE(f.motors.valid);
    EXPECT_FALSE(f.status.valid);
    EXPECT_EQ(f.motors.valid_mask, 0U);
}

TEST(ControlAllocatorModule, AppliesMotorSlewAndReportsAchievedPostSlewThrust)
{
    QuadAllocator allocator;
    ControlAllocatorModule module{allocator, 1.0F, 1000U};
    Fixtures f{};

    ASSERT_TRUE(module.update(f.torque, f.thrust, 110U, 0.01F, f.motors, f.status));
    f.thrust.timestamp_sample = 120U;
    f.thrust.xyz[2] = -0.9F;

    ASSERT_TRUE(module.update(f.torque, f.thrust, 130U, 0.01F, f.motors, f.status));
    for (float motor : f.motors.control) {
        EXPECT_NEAR(motor, 0.51F, 1.0e-6F);
    }
    EXPECT_EQ(f.status.limiting_reason, ControlLimitReason::MotorLimit);
    EXPECT_NEAR(f.status.achieved_thrust, 0.51F, 1.0e-6F);
}

TEST(ControlAllocatorModule, RejectsNonFiniteAndUnsupportedThrustWithoutPoisoningOutputs)
{
    QuadAllocator allocator;
    ControlAllocatorModule module{allocator};
    Fixtures f{};

    f.torque.xyz[1] = NAN;
    EXPECT_FALSE(module.update(f.torque, f.thrust, 110U, 0.01F, f.motors, f.status));
    EXPECT_FALSE(f.motors.valid);
    EXPECT_FALSE(f.status.valid);

    f.torque.xyz[1] = 0.0F;
    f.thrust.xyz[0] = 0.1F; // Lateral thrust is not implemented for the v1 quad.
    EXPECT_FALSE(module.update(f.torque, f.thrust, 110U, 0.01F, f.motors, f.status));

    f.thrust.xyz[0] = 0.0F;
    f.thrust.xyz[2] = 0.1F; // Positive z would request unsupported reverse thrust.
    EXPECT_FALSE(module.update(f.torque, f.thrust, 110U, 0.01F, f.motors, f.status));

    f.thrust.xyz[2] = -1.1F;
    EXPECT_FALSE(module.update(f.torque, f.thrust, 110U, 0.01F, f.motors, f.status));
    EXPECT_FALSE(f.motors.valid);
    EXPECT_FALSE(f.status.valid);
}

TEST(ControlAllocatorModule, RejectsInvalidTimeAndMisalignedSamples)
{
    QuadAllocator allocator;
    ControlAllocatorModule module{allocator, 10.0F, 100U};
    Fixtures f{};

    EXPECT_FALSE(module.update(f.torque, f.thrust, 110U, 0.0F, f.motors, f.status));
    EXPECT_FALSE(module.update(f.torque, f.thrust, 110U, NAN, f.motors, f.status));

    f.thrust.timestamp_sample = 500U;
    EXPECT_FALSE(module.update(f.torque, f.thrust, 510U, 0.01F, f.motors, f.status));
    EXPECT_FALSE(f.motors.valid);
}

TEST(ControlAllocatorModule, ReportsRollPitchYawAndThrustSaturationBits)
{
    QuadAllocator allocator;
    ControlAllocatorModule module{allocator, 1000.0F, 1000U};
    Fixtures f{};

    f.torque.xyz[0] = 0.8F;
    f.torque.xyz[1] = 0.8F;
    f.torque.xyz[2] = 0.8F;
    f.thrust.xyz[2] = -0.95F;

    ASSERT_TRUE(module.update(f.torque, f.thrust, 110U, 0.01F, f.motors, f.status));
    EXPECT_TRUE((f.status.saturation_flags & 0x01U) != 0U);
    EXPECT_TRUE((f.status.saturation_flags & 0x02U) != 0U);
    EXPECT_TRUE((f.status.saturation_flags & 0x04U) != 0U);
    EXPECT_TRUE((f.status.saturation_flags & 0x08U) != 0U);
    EXPECT_EQ(f.status.limiting_reason, ControlLimitReason::RollPitchPriority);
}


TEST(ControlAllocatorModule, ResetClearsSlewHistoryBeforeNextArmedEpoch)
{
    QuadAllocator allocator;
    ControlAllocatorModule module{allocator, 1.0F, 1000U};
    Fixtures f{};

    ASSERT_TRUE(module.update(f.torque, f.thrust, 110U, 0.01F, f.motors, f.status));
    f.thrust.timestamp_sample = 120U;
    f.thrust.xyz[2] = -0.9F;
    ASSERT_TRUE(module.update(f.torque, f.thrust, 130U, 0.01F, f.motors, f.status));
    EXPECT_NEAR(f.motors.control[0U], 0.51F, 1.0e-6F);

    module.reset();
    f.thrust.timestamp_sample = 140U;
    ASSERT_TRUE(module.update(f.torque, f.thrust, 150U, 0.01F, f.motors, f.status));
    EXPECT_NEAR(f.motors.control[0U], 0.9F, 1.0e-6F);
    EXPECT_TRUE(f.motors.valid);
}

