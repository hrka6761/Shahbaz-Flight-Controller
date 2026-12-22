#include <array>
#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>
#include "shahbaz/drivers/ms5611/MS5611.hpp"

namespace {
class CommandBus final : public shahbaz::platform::I2cBus {
public:
    shahbaz::platform::I2cStatus write(std::uint8_t address, const std::uint8_t* data,
                                       std::size_t length, std::uint32_t) noexcept override
    {
        last_address = address;
        last_length = length;
        last_command = data != nullptr && length > 0U ? data[0] : 0U;
        return shahbaz::platform::I2cStatus::Ok;
    }
    shahbaz::platform::I2cStatus read(std::uint8_t, std::uint8_t*, std::size_t,
                                      std::uint32_t) noexcept override
    { return shahbaz::platform::I2cStatus::BusError; }
    shahbaz::platform::I2cStatus write_read(std::uint8_t, const std::uint8_t*, std::size_t,
                                            std::uint8_t*, std::size_t, std::uint32_t) noexcept override
    { return shahbaz::platform::I2cStatus::BusError; }
    std::uint8_t last_address{0U};
    std::uint8_t last_command{0U};
    std::size_t last_length{0U};
};
} // namespace

TEST(MS5611, ConversionCommandsAreSingleByteI2cWrites)
{
    CommandBus bus;
    shahbaz::drivers::ms5611::MS5611 sensor{bus};
    ASSERT_EQ(sensor.start_temperature(), shahbaz::drivers::ms5611::Status::Ok);
    EXPECT_EQ(bus.last_address, 0x77U);
    EXPECT_EQ(bus.last_command, 0x54U);
    EXPECT_EQ(bus.last_length, 1U);
    ASSERT_EQ(sensor.start_pressure(), shahbaz::drivers::ms5611::Status::Ok);
    EXPECT_EQ(bus.last_command, 0x44U);
    EXPECT_EQ(bus.last_length, 1U);
}

TEST(MS5611, MatchesDatasheetReferenceVectorAndRejectsZeroAdc)
{
    const std::array<std::uint16_t,8> prom{0,40127,36924,23317,23282,33464,28312,0};
    shahbaz::drivers::ms5611::Reading out{};
    ASSERT_EQ(shahbaz::drivers::ms5611::MS5611::calculate_compensation(prom,9085466U,8569150U,out),shahbaz::drivers::ms5611::Status::Ok);
    EXPECT_NEAR(out.temperature_c,20.07F,0.01F);EXPECT_NEAR(out.pressure_pa,100009.0F,1.0F);EXPECT_TRUE(out.valid);
    out.valid=false;EXPECT_EQ(shahbaz::drivers::ms5611::MS5611::calculate_compensation(prom,0U,8569150U,out),shahbaz::drivers::ms5611::Status::InvalidData);EXPECT_FALSE(out.valid);
}
TEST(MS5611, CrcIsStableAndColdBranchProducesFiniteData)
{
    auto prom=std::array<std::uint16_t,8>{0,40127,36924,23317,23282,33464,28312,0};
    const auto crc=shahbaz::drivers::ms5611::MS5611::crc4(prom);EXPECT_LT(crc,16U);
    shahbaz::drivers::ms5611::Reading out{};EXPECT_EQ(shahbaz::drivers::ms5611::MS5611::calculate_compensation(prom,8000000U,7000000U,out),shahbaz::drivers::ms5611::Status::Ok);EXPECT_TRUE(std::isfinite(out.temperature_c));EXPECT_TRUE(std::isfinite(out.pressure_pa));
}
