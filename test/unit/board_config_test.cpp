#include <array>
#include <cstdint>

#include <gtest/gtest.h>

#include "shahbaz/board_config.hpp"

TEST(BoardConfig, EveryAssignedGpioMatchesTheWiringMap)
{
    using namespace shahbaz::board;

    constexpr std::array<std::uint8_t, 10U> expected{{
        4U, 5U, 6U, 7U,       // ESC1..ESC4
        8U, 9U,               // I2C SDA/SCL
        10U, 11U,             // Green/red LEDs
        12U, 13U,             // IMU interrupt / optional VL53L0X XSHUT
    }};

    EXPECT_TRUE(assigned_gpios_are_unique());
    EXPECT_EQ(kAssignedGpios, expected);
    EXPECT_EQ(kAssignedGpios.size(), expected.size());
}

TEST(BoardConfig, QuadXMotorOrderGpioAndRotationMatchTheContract)
{
    using namespace shahbaz::board;

    ASSERT_EQ(kMotors.size(), 4U);

    EXPECT_EQ(kMotors[0].position, MotorPosition::FrontLeft);
    EXPECT_EQ(kMotors[0].gpio, Pins::kEsc1);
    EXPECT_EQ(kMotors[0].direction, RotationDirection::Clockwise);

    EXPECT_EQ(kMotors[1].position, MotorPosition::FrontRight);
    EXPECT_EQ(kMotors[1].gpio, Pins::kEsc2);
    EXPECT_EQ(kMotors[1].direction, RotationDirection::CounterClockwise);

    EXPECT_EQ(kMotors[2].position, MotorPosition::RearLeft);
    EXPECT_EQ(kMotors[2].gpio, Pins::kEsc3);
    EXPECT_EQ(kMotors[2].direction, RotationDirection::CounterClockwise);

    EXPECT_EQ(kMotors[3].position, MotorPosition::RearRight);
    EXPECT_EQ(kMotors[3].gpio, Pins::kEsc4);
    EXPECT_EQ(kMotors[3].direction, RotationDirection::Clockwise);
}

TEST(BoardConfig, I2cPinsAndDefaultAddressesMatchTheWiringContract)
{
    using namespace shahbaz::board;

    EXPECT_EQ(Pins::kI2cSda, 8U);
    EXPECT_EQ(Pins::kI2cScl, 9U);

    EXPECT_EQ(I2cAddress::kMpu6050, 0x68U);
    EXPECT_EQ(I2cAddress::kMs5611, 0x77U);
    EXPECT_EQ(I2cAddress::kVl53l0x, 0x29U);
    EXPECT_EQ(I2cAddress::kSht30, 0x44U);
}

TEST(BoardConfig, DedicatedSignalPinsAreMappedCorrectly)
{
    using namespace shahbaz::board;

    EXPECT_EQ(Pins::kLedGreen, 10U);
    EXPECT_EQ(Pins::kLedRed, 11U);
    EXPECT_EQ(Pins::kImuInterrupt, 12U);
    EXPECT_EQ(Pins::kVl53l0xXshut, 13U);
}

TEST(BoardConfig, ImuMountConfigurationMatchesTheMechanicalContract)
{
    using namespace shahbaz::board;

    EXPECT_TRUE(ImuMount::kLevel);
    EXPECT_TRUE(ImuMount::kComponentsUp);
    EXPECT_TRUE(ImuMount::kPositiveXForward);
}
