/**
 * @file board_config_test.cpp
 * @brief Host checks for the ESP32-S3 board pin and motor mapping.
 */

#include <gtest/gtest.h>

#include "shahbaz/board_config.hpp"

TEST(BoardConfig, PinAssignmentsAreUnique)
{
    EXPECT_TRUE(shahbaz::board::assigned_gpios_are_unique());
}

TEST(BoardConfig, EscPinsMatchQuadXMotorOrder)
{
    using shahbaz::board::kMotors;
    EXPECT_EQ(kMotors[0U].gpio, 4U);
    EXPECT_EQ(kMotors[1U].gpio, 5U);
    EXPECT_EQ(kMotors[2U].gpio, 6U);
    EXPECT_EQ(kMotors[3U].gpio, 7U);
}

TEST(BoardConfig, I2cAndStatusPinsMatchWiring)
{
    using shahbaz::board::Pins;
    EXPECT_EQ(Pins::kI2cSda, 8U);
    EXPECT_EQ(Pins::kI2cScl, 9U);
    EXPECT_EQ(Pins::kLedGreen, 10U);
    EXPECT_EQ(Pins::kLedRed, 11U);
    EXPECT_EQ(Pins::kImuInterrupt, 12U);
    EXPECT_EQ(Pins::kVl53l0xXshut, 13U);
}
