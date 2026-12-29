/**
 * @file drivers_test.cpp
 * @brief Host tests for shared sensor-driver helpers and LED policy.
 */

#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/drivers/I2CDevice.hpp"
#include "shahbaz/drivers/LedController.hpp"
#include "shahbaz/drivers/SensorHelpers.hpp"

TEST(Drivers, I2CDevicePreservesIdentityAndReadsAndWritesRegisters)
{
    shahbaz::test::FakeI2CBus bus;
    const shahbaz::drivers::DeviceId id{
        shahbaz::drivers::DeviceBusType::I2c, 0x68U, 0x42U};
    shahbaz::drivers::I2CDevice device{bus, id, 2500U};

    EXPECT_EQ(device.device_id().bus_type, shahbaz::drivers::DeviceBusType::I2c);
    EXPECT_EQ(device.device_id().addr, 0x68U);
    EXPECT_EQ(device.device_id().devtype, 0x42U);
    EXPECT_EQ(device.address(), 0x68U);

    EXPECT_EQ(device.write_command(0x6BU), shahbaz::platform::I2cStatus::Ok);
    EXPECT_EQ(device.write_reg(0x6BU, 0x01U), shahbaz::platform::I2cStatus::Ok);

    const std::uint8_t raw[3U]{0x12U, 0x34U, 0x56U};
    bus.set_read_data(raw, 3U);

    std::uint8_t value = 0U;
    EXPECT_EQ(device.read_reg(0x75U, value), shahbaz::platform::I2cStatus::Ok);
    EXPECT_EQ(value, 0x12U);

    std::uint8_t values[3U]{};
    EXPECT_EQ(device.read_regs(0x3BU, values, 3U), shahbaz::platform::I2cStatus::Ok);
    EXPECT_EQ(values[0U], 0x12U);
    EXPECT_EQ(values[1U], 0x34U);
    EXPECT_EQ(values[2U], 0x56U);
    EXPECT_EQ(device.error_count(), 0U);
}

TEST(Drivers, I2CDeviceCountsEachFailedTransaction)
{
    shahbaz::test::FakeI2CBus bus;
    shahbaz::drivers::I2CDevice device{bus, 0x68U};

    for (std::uint32_t failure = 1U; failure <= 2U; ++failure) {
        bus.set_next_status(shahbaz::platform::I2cStatus::Nack);
        EXPECT_EQ(device.write_reg(0x6BU, 0U), shahbaz::platform::I2cStatus::Nack);
        EXPECT_EQ(device.error_count(), failure);
    }

    bus.set_next_status(shahbaz::platform::I2cStatus::Timeout);
    std::uint8_t value = 0U;
    EXPECT_EQ(device.read_reg(0x75U, value), shahbaz::platform::I2cStatus::Timeout);
    EXPECT_EQ(device.error_count(), 3U);

    EXPECT_EQ(device.read_regs(0x3BU, nullptr, 1U),
              shahbaz::platform::I2cStatus::InvalidArgument);
    EXPECT_EQ(device.read_regs(0x3BU, &value, 0U),
              shahbaz::platform::I2cStatus::InvalidArgument);
    EXPECT_EQ(device.error_count(), 3U);
}

TEST(Drivers, SensorHelpersScaleToSIAndPreserveSampleTime)
{
    const std::int16_t raw[3U]{100, -200, 300};
    shahbaz::msg::SensorAccel accel{};
    shahbaz::drivers::AccelHelper accel_helper{0.01F};

    ASSERT_TRUE(accel_helper.publish(raw, 45U, 42U, accel));
    EXPECT_FLOAT_EQ(accel.xyz_m_s2[0U], 1.0F);
    EXPECT_FLOAT_EQ(accel.xyz_m_s2[1U], -2.0F);
    EXPECT_FLOAT_EQ(accel.xyz_m_s2[2U], 3.0F);
    EXPECT_EQ(accel.timestamp, 45U);
    EXPECT_EQ(accel.timestamp_sample, 42U);
    EXPECT_TRUE(accel.valid);
    EXPECT_FALSE(accel.clipping);

    shahbaz::msg::SensorGyro gyro{};
    shahbaz::drivers::GyroHelper gyro_helper{0.001F};
    ASSERT_TRUE(gyro_helper.publish(raw, 45U, 42U, gyro));
    EXPECT_FLOAT_EQ(gyro.xyz_rad_s[0U], 0.1F);
    EXPECT_FLOAT_EQ(gyro.xyz_rad_s[1U], -0.2F);
    EXPECT_FLOAT_EQ(gyro.xyz_rad_s[2U], 0.3F);
    EXPECT_EQ(gyro.timestamp, 45U);
    EXPECT_EQ(gyro.timestamp_sample, 42U);
    EXPECT_TRUE(gyro.valid);
    EXPECT_FALSE(gyro.clipping);
}

TEST(Drivers, SensorHelpersMarkFullScaleSamplesAsClipped)
{
    const std::int16_t raw[3U]{
        std::numeric_limits<std::int16_t>::min(), 0,
        std::numeric_limits<std::int16_t>::max()};

    shahbaz::msg::SensorAccel accel{};
    shahbaz::drivers::AccelHelper accel_helper{0.001F};
    ASSERT_TRUE(accel_helper.publish(raw, 10U, accel));
    EXPECT_TRUE(accel.valid);
    EXPECT_TRUE(accel.clipping);

    shahbaz::msg::SensorGyro gyro{};
    shahbaz::drivers::GyroHelper gyro_helper{0.001F};
    ASSERT_TRUE(gyro_helper.publish(raw, 10U, gyro));
    EXPECT_TRUE(gyro.valid);
    EXPECT_TRUE(gyro.clipping);
}

TEST(Drivers, SensorHelpersInvalidateOutputWhenInputOrScaleIsInvalid)
{
    const std::int16_t raw[3U]{1, 2, 3};
    shahbaz::msg::SensorAccel accel{};
    accel.valid = true;
    accel.clipping = true;

    shahbaz::drivers::AccelHelper invalid_accel_scale{0.0F};
    EXPECT_FALSE(invalid_accel_scale.publish(raw, 10U, accel));
    EXPECT_FALSE(accel.valid);
    EXPECT_FALSE(accel.clipping);

    shahbaz::drivers::AccelHelper valid_accel_scale{0.01F};
    EXPECT_FALSE(valid_accel_scale.publish(nullptr, 10U, accel));
    EXPECT_FALSE(accel.valid);

    shahbaz::msg::SensorGyro gyro{};
    gyro.valid = true;
    gyro.clipping = true;
    shahbaz::drivers::GyroHelper invalid_gyro_scale{-1.0F};
    EXPECT_FALSE(invalid_gyro_scale.publish(raw, 10U, gyro));
    EXPECT_FALSE(gyro.valid);
    EXPECT_FALSE(gyro.clipping);

    const std::int16_t full_scale[3U]{
        std::numeric_limits<std::int16_t>::max(), 0, 0};
    shahbaz::drivers::AccelHelper overflowing_accel_scale{
        std::numeric_limits<float>::max()};
    EXPECT_FALSE(overflowing_accel_scale.publish(full_scale, 11U, accel));
    EXPECT_FALSE(accel.valid);

    shahbaz::drivers::GyroHelper overflowing_gyro_scale{
        std::numeric_limits<float>::max()};
    EXPECT_FALSE(overflowing_gyro_scale.publish(full_scale, 11U, gyro));
    EXPECT_FALSE(gyro.valid);
}

TEST(Drivers, LedControllerUsesFakeClockForBlinkAndStatus)
{
    shahbaz::test::FakeClock clock;
    shahbaz::test::FakeGpio gpio;
    shahbaz::drivers::LedController led{gpio};

    ASSERT_EQ(led.init(), shahbaz::platform::GpioStatus::Ok);

    shahbaz::msg::LedControl control{};
    control.valid = true;
    control.green_on = true;
    control.red_blink = true;

    ASSERT_EQ(led.update(control, clock.now()), shahbaz::platform::GpioStatus::Ok);
    bool level = false;
    ASSERT_EQ(gpio.read(11U, level), shahbaz::platform::GpioStatus::Ok);
    EXPECT_TRUE(level);
    ASSERT_EQ(gpio.read(10U, level), shahbaz::platform::GpioStatus::Ok);
    EXPECT_FALSE(level); // Red warning overrides a contradictory green request.

    clock.advance_us(499999U);
    ASSERT_EQ(led.update(control, clock.now()), shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.read(11U, level), shahbaz::platform::GpioStatus::Ok);
    EXPECT_TRUE(level);

    clock.advance_us(1U);
    ASSERT_EQ(led.update(control, clock.now()), shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.read(11U, level), shahbaz::platform::GpioStatus::Ok);
    EXPECT_FALSE(level);

    clock.advance_us(500000U);
    ASSERT_EQ(led.update(control, clock.now()), shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.read(11U, level), shahbaz::platform::GpioStatus::Ok);
    EXPECT_TRUE(level);

    control.red_blink = false;
    control.green_on = true;
    ASSERT_EQ(led.update(control, clock.now()), shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.read(10U, level), shahbaz::platform::GpioStatus::Ok);
    EXPECT_TRUE(level);
    ASSERT_EQ(gpio.read(11U, level), shahbaz::platform::GpioStatus::Ok);
    EXPECT_FALSE(level);

    control.valid = false;
    ASSERT_EQ(led.update(control, clock.now()), shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.read(10U, level), shahbaz::platform::GpioStatus::Ok);
    EXPECT_FALSE(level);
}
