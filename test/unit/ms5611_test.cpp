#include <array>
#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>
#include "shahbaz/drivers/ms5611/MS5611.hpp"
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
