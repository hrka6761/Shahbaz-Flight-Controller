#include <cstdint>
#include <gtest/gtest.h>
#include "fake_platform.hpp"
#include "shahbaz/drivers/I2CDevice.hpp"
#include "shahbaz/drivers/LedController.hpp"
#include "shahbaz/drivers/SensorHelpers.hpp"

TEST(Drivers, I2CRegisterHelpersCountFailures)
{
    shahbaz::test::FakeI2CBus bus; shahbaz::drivers::I2CDevice device{bus,0x68U};
    std::uint8_t raw[2]{0x12U,0x34U}; bus.set_read_data(raw,2U);
    std::uint8_t value=0U; EXPECT_EQ(device.read_reg(0x75U,value),shahbaz::platform::I2cStatus::Ok);
    EXPECT_EQ(value,0x12U); bus.set_next_status(shahbaz::platform::I2cStatus::Nack);
    EXPECT_EQ(device.write_reg(0x6BU,0U),shahbaz::platform::I2cStatus::Nack); EXPECT_EQ(device.error_count(),1U);
}
TEST(Drivers, SensorHelpersScaleToSIAndRejectInvalidScale)
{
    const std::int16_t raw[3]{100,-200,300}; shahbaz::msg::SensorAccel accel{};
    shahbaz::drivers::AccelHelper helper{0.01F}; ASSERT_TRUE(helper.publish(raw,42U,accel));
    EXPECT_FLOAT_EQ(accel.xyz_m_s2[1],-2.0F); EXPECT_EQ(accel.timestamp_sample,42U); EXPECT_TRUE(accel.valid);
    shahbaz::drivers::GyroHelper bad{0.0F}; shahbaz::msg::SensorGyro gyro{}; EXPECT_FALSE(bad.publish(raw,42U,gyro)); EXPECT_FALSE(gyro.valid);
}
TEST(Drivers, LedPolicyUsesDocumentedPinsAndHalfSecondBlink)
{
    shahbaz::test::FakeGpio gpio; shahbaz::drivers::LedController led{gpio}; ASSERT_EQ(led.init(),shahbaz::platform::GpioStatus::Ok);
    shahbaz::msg::LedControl control{}; control.valid=true; control.red_blink=true;
    ASSERT_EQ(led.update(control,0U),shahbaz::platform::GpioStatus::Ok); bool level=false;
    ASSERT_EQ(gpio.read(11U,level),shahbaz::platform::GpioStatus::Ok); EXPECT_TRUE(level);
    ASSERT_EQ(led.update(control,500000U),shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.read(11U,level),shahbaz::platform::GpioStatus::Ok); EXPECT_FALSE(level);
}
