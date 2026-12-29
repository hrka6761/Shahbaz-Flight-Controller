/**
 * @file status_leds_test.cpp
 * @brief Host tests for the two-state GPIO10/11 link indicators.
 */

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/drivers/lights/StatusLeds.hpp"

namespace {

void expect_levels(
    const shahbaz::test::FakeGpio& gpio,
    const bool expected_green,
    const bool expected_red)
{
    bool green = true;
    bool red = true;
    ASSERT_EQ(gpio.read(10U, green), shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.read(11U, red), shahbaz::platform::GpioStatus::Ok);
    EXPECT_EQ(green, expected_green);
    EXPECT_EQ(red, expected_red);
    EXPECT_FALSE(green && red);
}

} // namespace

TEST(StatusLeds, BootConfiguresBothOutputsAndForcesPreviouslyHighPinsOff)
{
    shahbaz::test::FakeGpio gpio;
    ASSERT_EQ(gpio.configure(10U, shahbaz::platform::GpioDirection::Output),
              shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.configure(11U, shahbaz::platform::GpioDirection::Output),
              shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.write(10U, true), shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.write(11U, true), shahbaz::platform::GpioStatus::Ok);

    shahbaz::drivers::lights::StatusLeds leds{gpio};
    ASSERT_EQ(leds.init(), shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, false);
}

TEST(StatusLeds, ValidLinkAndHeartbeatKeepGreenSteadyAndRedOff)
{
    shahbaz::test::FakeGpio gpio;
    shahbaz::drivers::lights::StatusLeds leds{gpio};
    ASSERT_EQ(leds.init(), shahbaz::platform::GpioStatus::Ok);

    for (const std::uint64_t now_us : {0U, 499999U, 500000U, 999999U, 1500000U}) {
        ASSERT_EQ(leds.update(true, true, now_us),
                  shahbaz::platform::GpioStatus::Ok);
        expect_levels(gpio, true, false);
    }
}

TEST(StatusLeds, InvalidLinkTurnsGreenOffAndBlinksRedFor500MillisecondsEach)
{
    shahbaz::test::FakeGpio gpio;
    shahbaz::drivers::lights::StatusLeds leds{gpio};
    ASSERT_EQ(leds.init(), shahbaz::platform::GpioStatus::Ok);

    constexpr std::uint64_t start_us = 123456U;
    ASSERT_EQ(leds.update(false, true, start_us),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, true);

    ASSERT_EQ(leds.update(false, true, start_us + 499999U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, true);

    ASSERT_EQ(leds.update(false, true, start_us + 500000U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, false);

    ASSERT_EQ(leds.update(false, true, start_us + 999999U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, false);

    ASSERT_EQ(leds.update(false, true, start_us + 1000000U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, true);
}

TEST(StatusLeds, InvalidHeartbeatUsesTheSameRedWarningAndRestartsOnPhase)
{
    shahbaz::test::FakeGpio gpio;
    shahbaz::drivers::lights::StatusLeds leds{gpio};
    ASSERT_EQ(leds.init(), shahbaz::platform::GpioStatus::Ok);

    ASSERT_EQ(leds.update(true, true, 2000000U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, true, false);

    ASSERT_EQ(leds.update(true, false, 3000000U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, true);

    ASSERT_EQ(leds.update(true, false, 3500000U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, false);

    ASSERT_EQ(leds.update(true, true, 4000000U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, true, false);

    ASSERT_EQ(leds.update(false, true, 8000000U),
              shahbaz::platform::GpioStatus::Ok);
    expect_levels(gpio, false, true);
}

TEST(StatusLeds, EveryInputCombinationKeepsTheTwoOutputsMutuallyExclusive)
{
    shahbaz::test::FakeGpio gpio;
    shahbaz::drivers::lights::StatusLeds leds{gpio};
    ASSERT_EQ(leds.init(), shahbaz::platform::GpioStatus::Ok);

    for (const bool link_valid : {false, true}) {
        for (const bool heartbeat_valid : {false, true}) {
            for (const std::uint64_t now_us :
                 {0U, 500000U, 1000000U, 1500000U}) {
                ASSERT_EQ(leds.update(link_valid, heartbeat_valid, now_us),
                          shahbaz::platform::GpioStatus::Ok);
                bool green = false;
                bool red = false;
                ASSERT_EQ(gpio.read(10U, green),
                          shahbaz::platform::GpioStatus::Ok);
                ASSERT_EQ(gpio.read(11U, red),
                          shahbaz::platform::GpioStatus::Ok);
                EXPECT_FALSE(green && red);
                if (link_valid && heartbeat_valid) {
                    EXPECT_TRUE(green);
                    EXPECT_FALSE(red);
                } else {
                    EXPECT_FALSE(green);
                }
            }
        }
    }
}
