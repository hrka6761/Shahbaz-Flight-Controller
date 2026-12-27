#include <gtest/gtest.h>

#include "shahbaz/board_config.hpp"

TEST(BoardConfig, GpiosAreUnique)
{
    EXPECT_TRUE(shahbaz::board::assigned_gpios_are_unique());
    EXPECT_EQ(shahbaz::board::kAssignedGpios.size(), 10U);
}

TEST(BoardConfig, EscMotorMappingIsCorrect)
{
    using namespace shahbaz::board;

    ASSERT_EQ(kMotors.size(), 4U);

    EXPECT_EQ(kMotors[0].position, MotorPosition::FrontLeft);
    EXPECT_EQ(kMotors[0].gpio, Pins::kEsc1);

    EXPECT_EQ(kMotors[1].position, MotorPosition::FrontRight);
    EXPECT_EQ(kMotors[1].gpio, Pins::kEsc2);

    EXPECT_EQ(kMotors[2].position, MotorPosition::RearLeft);
    EXPECT_EQ(kMotors[2].gpio, Pins::kEsc3);

    EXPECT_EQ(kMotors[3].position, MotorPosition::RearRight);
    EXPECT_EQ(kMotors[3].gpio, Pins::kEsc4);
}

TEST(BoardConfig, I2cConfigurationIsCorrect)
{
    using namespace shahbaz::board;

    EXPECT_EQ(Pins::kI2cSda, 8U);
    EXPECT_EQ(Pins::kI2cScl, 9U);

    EXPECT_EQ(I2cAddress::kMpu6050, 0x68U);
    EXPECT_EQ(I2cAddress::kMs5611, 0x77U);
    EXPECT_EQ(I2cAddress::kVl53l0x, 0x29U);
    EXPECT_EQ(I2cAddress::kSht30, 0x44U);
}

TEST(BoardConfig, ImuMountConfigurationIsCorrect)
{
    using namespace shahbaz::board;

    EXPECT_TRUE(ImuMount::kLevel);
    EXPECT_TRUE(ImuMount::kComponentsUp);
    EXPECT_TRUE(ImuMount::kPositiveXForward);
}
