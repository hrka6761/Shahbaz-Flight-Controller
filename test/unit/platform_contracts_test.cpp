/**
 * @file platform_contracts_test.cpp
 * @brief Host tests for platform contracts and deterministic hardware fakes.
 */

#include <cstdint>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/platform/hrt.hpp"

TEST(FakeClock, AdvancesMonotonicallyAndSaturatesOnOverflow)
{
    shahbaz::test::FakeClock clock;
    clock.advance_us(25U);
    EXPECT_EQ(clock.now(), 25U);
    clock.advance_us(UINT64_MAX);
    EXPECT_EQ(clock.now(), UINT64_MAX);
}

TEST(Hrt, ElapsedTimeDoesNotUnderflowWhenTimestampIsInFuture)
{
    EXPECT_EQ(shahbaz::platform::hrt_elapsed_time(20U, 10U), 0U);
    EXPECT_EQ(shahbaz::platform::hrt_elapsed_time(10U, 25U), 15U);
}

TEST(HostMutex, LockGuardLocksAndUnlocks)
{
    shahbaz::test::HostMutex mutex;
    EXPECT_TRUE(mutex.try_lock());
    mutex.unlock();
    {
        shahbaz::platform::LockGuard guard(mutex);
        EXPECT_TRUE(mutex.is_locked());
    }
    EXPECT_FALSE(mutex.is_locked());
    EXPECT_TRUE(mutex.try_lock());
    mutex.unlock();
}

TEST(FakeI2cBus, InjectsTimeoutAndNack)
{
    shahbaz::test::FakeI2CBus bus;
    const std::uint8_t byte = 0xA5U;
    bus.set_next_status(shahbaz::platform::I2cStatus::Timeout);
    EXPECT_EQ(bus.write(0x68U, &byte, 1U, 1000U), shahbaz::platform::I2cStatus::Timeout);
    bus.set_next_status(shahbaz::platform::I2cStatus::Nack);
    EXPECT_EQ(bus.write(0x68U, &byte, 1U, 1000U), shahbaz::platform::I2cStatus::Nack);
}

TEST(FakeGpio, StoresConfiguredOutputLevel)
{
    shahbaz::test::FakeGpio gpio;
    EXPECT_EQ(gpio.configure_output(10U), shahbaz::platform::GpioStatus::Ok);
    EXPECT_EQ(gpio.write(10U, true), shahbaz::platform::GpioStatus::Ok);
    bool high = false;
    ASSERT_EQ(gpio.read(10U, high), shahbaz::platform::GpioStatus::Ok);
    EXPECT_TRUE(high);
}

TEST(FakeNvs, StoresAndLoadsTypedValues)
{
    shahbaz::test::FakeNvs storage;
    ASSERT_EQ(storage.write_u32("boot_count", 7U), shahbaz::platform::StorageStatus::Ok);
    std::uint32_t count = 0U;
    ASSERT_EQ(storage.read_u32("boot_count", count), shahbaz::platform::StorageStatus::Ok);
    EXPECT_EQ(count, 7U);

    ASSERT_EQ(storage.write_float("trim", 0.25F), shahbaz::platform::StorageStatus::Ok);
    float trim = 0.0F;
    ASSERT_EQ(storage.read_float("trim", trim), shahbaz::platform::StorageStatus::Ok);
    EXPECT_FLOAT_EQ(trim, 0.25F);
}
