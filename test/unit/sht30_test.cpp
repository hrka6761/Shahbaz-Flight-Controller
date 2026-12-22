#include <gtest/gtest.h>
#include "fake_platform.hpp"
#include "shahbaz/drivers/sht30/SHT30.hpp"
TEST(SHT30, DecodesTemperatureHumidityAndRejectsEitherBadCrc)
{
    std::uint8_t b[6]{0x66,0x66,0,0x80,0x00,0};b[2]=shahbaz::system::crc8_sht30(b,2);b[5]=shahbaz::system::crc8_sht30(b+3,2);
    shahbaz::msg::SensorHygrometer m{};ASSERT_EQ(shahbaz::drivers::sht30::SHT30::decode(b,88,m),shahbaz::drivers::sht30::Status::Ok);EXPECT_NEAR(m.temperature_c,25.0F,0.01F);EXPECT_NEAR(m.humidity_rh,50.0F,0.01F);
    b[5]^=1U;EXPECT_EQ(shahbaz::drivers::sht30::SHT30::decode(b,89,m),shahbaz::drivers::sht30::Status::CrcError);EXPECT_FALSE(m.valid);
}
TEST(SHT30, SupportsExplicitAlternateAddress)
{shahbaz::test::FakeI2CBus bus;shahbaz::drivers::sht30::SHT30 sensor{bus,0x45U};EXPECT_EQ(sensor.start_measurement(),shahbaz::drivers::sht30::Status::Ok);}
