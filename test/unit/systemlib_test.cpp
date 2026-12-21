/**
 * @file systemlib_test.cpp
 * @brief Boundary and reference-vector tests for static system utilities.
 */

#include <array>
#include <cstdint>

#include <gtest/gtest.h>

#include "shahbaz/system/Crc.hpp"
#include "shahbaz/system/Hysteresis.hpp"
#include "shahbaz/system/PerfCounter.hpp"
#include "shahbaz/system/RingBuffer.hpp"

TEST(Hysteresis, ChangesExactlyAtDelayAndCancelsOnBounce)
{
    shahbaz::system::Hysteresis hysteresis{false, 100U};
    EXPECT_FALSE(hysteresis.update(true, 1000U));
    EXPECT_FALSE(hysteresis.update(true, 1099U));
    EXPECT_TRUE(hysteresis.update(true, 1100U));

    EXPECT_TRUE(hysteresis.update(false, 1200U));
    EXPECT_TRUE(hysteresis.update(true, 1250U));
    EXPECT_TRUE(hysteresis.update(false, 1300U));
    EXPECT_TRUE(hysteresis.update(false, 1399U));
    EXPECT_FALSE(hysteresis.update(false, 1400U));
}

TEST(Hysteresis, ZeroDelayChangesImmediatelyAndFutureTimeDoesNotUnderflow)
{
    shahbaz::system::Hysteresis immediate{false, 0U};
    EXPECT_TRUE(immediate.update(true, 5U));

    shahbaz::system::Hysteresis delayed{false, 10U};
    EXPECT_FALSE(delayed.update(true, 100U));
    EXPECT_FALSE(delayed.update(true, 99U));
    EXPECT_TRUE(delayed.update(true, 110U));
}

TEST(RingBuffer, RejectsPushWhenFullAndCanExplicitlyOverwriteOldest)
{
    shahbaz::system::RingBuffer<int, 3U> buffer;
    EXPECT_TRUE(buffer.empty());
    EXPECT_TRUE(buffer.push(1));
    EXPECT_TRUE(buffer.push(2));
    EXPECT_TRUE(buffer.push(3));
    EXPECT_TRUE(buffer.full());
    EXPECT_FALSE(buffer.push(4));
    EXPECT_TRUE(buffer.push_overwrite(4));
    EXPECT_EQ(buffer.size(), 3U);

    int value = 0;
    ASSERT_TRUE(buffer.pop(value));
    EXPECT_EQ(value, 2);
    ASSERT_TRUE(buffer.pop(value));
    EXPECT_EQ(value, 3);
    ASSERT_TRUE(buffer.pop(value));
    EXPECT_EQ(value, 4);
    EXPECT_FALSE(buffer.pop(value));
    EXPECT_TRUE(buffer.empty());
}

TEST(PerfCounter, TracksCountElapsedStatisticsAndErrors)
{
    shahbaz::system::PerfCounter count_counter{shahbaz::system::PerfCounterMode::Count};
    count_counter.increment();
    EXPECT_EQ(count_counter.count(), 1U);

    shahbaz::system::PerfCounter counter{shahbaz::system::PerfCounterMode::Elapsed};
    counter.record_elapsed(10U);
    counter.record_elapsed(20U);
    counter.record_error();
    EXPECT_EQ(counter.count(), 2U);
    EXPECT_EQ(counter.min_elapsed_us(), 10U);
    EXPECT_EQ(counter.max_elapsed_us(), 20U);
    EXPECT_FLOAT_EQ(counter.mean_elapsed_us(), 15.0F);
    EXPECT_EQ(counter.error_count(), 1U);
}

TEST(PerfCounter, IntervalModeUsesMonotonicTimestamps)
{
    shahbaz::system::PerfCounter counter{shahbaz::system::PerfCounterMode::Interval};
    EXPECT_FALSE(counter.record_interval(100U));
    EXPECT_TRUE(counter.record_interval(150U));
    EXPECT_FALSE(counter.record_interval(140U));
    EXPECT_EQ(counter.count(), 2U);
    EXPECT_EQ(counter.mean_elapsed_us(), 50.0F);
}

TEST(Crc, MatchesSht30DatasheetVector)
{
    constexpr std::array<std::uint8_t, 2U> data{{0xBEU, 0xEFU}};
    EXPECT_EQ(shahbaz::system::crc8_sht30(data.data(), data.size()), 0x92U);
}

TEST(Crc, Crc16CcittMatchesReferenceAndDetectsOneOrTwoBitChanges)
{
    constexpr std::array<std::uint8_t, 9U> text{{'1', '2', '3', '4', '5', '6', '7', '8', '9'}};
    EXPECT_EQ(shahbaz::system::crc16_ccitt(text.data(), text.size()), 0x29B1U);

    auto one_bit_error = text;
    one_bit_error[2U] ^= 0x01U;
    EXPECT_NE(shahbaz::system::crc16_ccitt(one_bit_error.data(), one_bit_error.size()), 0x29B1U);

    auto two_bit_error = text;
    two_bit_error[2U] ^= 0x01U;
    two_bit_error[6U] ^= 0x40U;
    EXPECT_NE(shahbaz::system::crc16_ccitt(two_bit_error.data(), two_bit_error.size()), 0x29B1U);
}
