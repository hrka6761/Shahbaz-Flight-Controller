/**
 * @file platform_contracts_test.cpp
 * @brief Host tests for platform contracts and deterministic hardware fakes.
 */
#include <cstdint>
#include <gtest/gtest.h>
#include "fake_platform.hpp"
#include "shahbaz/platform/gpio.hpp"
#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/i2c_bus.hpp"
#include "shahbaz/platform/log.hpp"
#include "shahbaz/platform/pwm_timer.hpp"
#include "shahbaz/platform/rtos.hpp"
#include "shahbaz/platform/storage.hpp"
#include "shahbaz/platform/wifi_transport.hpp"

namespace {
void count_callback(void* context)
{
    auto* count = static_cast<std::uint32_t*>(context);
    ++(*count);
}
void count_task(void* context)
{
    auto* count = static_cast<std::uint32_t*>(context);
    ++(*count);
}
} // namespace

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
TEST(Hrt, HostAbsoluteTimeIsMonotonic)
{
    const auto first = shahbaz::platform::hrt_absolute_time();
    const auto second = shahbaz::platform::hrt_absolute_time();
    EXPECT_GE(second, first);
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
TEST(HostBinarySemaphore, TakeGiveAndTimeoutAreDeterministic)
{
    shahbaz::test::HostBinarySemaphore semaphore(true);
    EXPECT_EQ(semaphore.take(0U), shahbaz::platform::RtosStatus::Ok);
    EXPECT_EQ(semaphore.take(0U), shahbaz::platform::RtosStatus::Timeout);
    EXPECT_EQ(semaphore.give(), shahbaz::platform::RtosStatus::Ok);
    EXPECT_EQ(semaphore.take(0U), shahbaz::platform::RtosStatus::Ok);
}
TEST(HostTaskNotify, CountsNotificationsAndClearsOnWait)
{
    shahbaz::test::HostTaskNotify notification;
    EXPECT_EQ(notification.notify(), shahbaz::platform::RtosStatus::Ok);
    EXPECT_EQ(notification.notify(), shahbaz::platform::RtosStatus::Ok);
    std::uint32_t value = 0U;
    EXPECT_EQ(notification.wait(0U, value), shahbaz::platform::RtosStatus::Ok);
    EXPECT_EQ(value, 2U);
    EXPECT_EQ(notification.wait(0U, value), shahbaz::platform::RtosStatus::Timeout);
}
TEST(HostRtos, ValidatesAndRunsRecordedTaskEntry)
{
    shahbaz::test::HostRtos rtos;
    std::uint32_t calls = 0U;
    const shahbaz::platform::TaskConfig config{"host-test", 512U, 3U, -1};
    shahbaz::platform::TaskHandle handle = nullptr;
    EXPECT_EQ(rtos.create_task(&count_task, &calls, config, handle), shahbaz::platform::RtosStatus::Ok);
    ASSERT_NE(handle, nullptr);
    const auto* stored = rtos.task_config(handle);
    ASSERT_NE(stored, nullptr);
    EXPECT_STREQ(stored->name, "host-test");
    EXPECT_EQ(stored->stack_size_bytes, 512U);
    EXPECT_EQ(stored->priority, 3U);
    EXPECT_EQ(stored->core_id, -1);
    EXPECT_EQ(rtos.run(handle), shahbaz::platform::RtosStatus::Ok);
    EXPECT_EQ(calls, 1U);
    EXPECT_EQ(rtos.run(handle), shahbaz::platform::RtosStatus::Ok);
    EXPECT_EQ(calls, 2U);
}
TEST(HostRtos, RejectsInvalidTaskConfiguration)
{
    shahbaz::test::HostRtos rtos;
    const shahbaz::platform::TaskConfig config{"", 0U, 0U, -2};
    shahbaz::platform::TaskHandle handle = nullptr;
    EXPECT_EQ(rtos.create_task(&count_task, nullptr, config, handle), shahbaz::platform::RtosStatus::InvalidArgument);
    EXPECT_EQ(handle, nullptr);
    EXPECT_EQ(rtos.create_task(nullptr, nullptr, config, handle), shahbaz::platform::RtosStatus::InvalidArgument);
    EXPECT_EQ(handle, nullptr);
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
TEST(FakeI2cBus, ReadsFixedBufferAndRejectsInvalidAddresses)
{
    shahbaz::test::FakeI2CBus bus;
    const std::uint8_t expected[]{0x12U, 0x34U, 0x56U};
    bus.set_read_data(expected, sizeof(expected));
    std::uint8_t received[3]{};
    EXPECT_EQ(bus.read(0x68U, received, sizeof(received), 1000U), shahbaz::platform::I2cStatus::Ok);
    EXPECT_EQ(received[0], expected[0]);
    EXPECT_EQ(received[1], expected[1]);
    EXPECT_EQ(received[2], expected[2]);
    EXPECT_EQ(bus.read(0x80U, received, sizeof(received), 1000U), shahbaz::platform::I2cStatus::InvalidArgument);
}
TEST(FakeI2cBus, WriteReadUsesConfiguredResponseBuffer)
{
    shahbaz::test::FakeI2CBus bus;
    const std::uint8_t response[]{0xBEU, 0xEFU};
    const std::uint8_t command = 0x10U;
    bus.set_read_data(response, sizeof(response));
    std::uint8_t received[2]{};
    EXPECT_EQ(bus.write_read(0x77U, &command, 1U, received, sizeof(received), 1000U),
              shahbaz::platform::I2cStatus::Ok);
    EXPECT_EQ(received[0], response[0]);
    EXPECT_EQ(received[1], response[1]);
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
TEST(FakeGpio, InputEdgesDispatchOnlyMatchingIsr)
{
    shahbaz::test::FakeGpio gpio;
    std::uint32_t calls = 0U;
    ASSERT_EQ(gpio.configure_input(12U), shahbaz::platform::GpioStatus::Ok);
    ASSERT_EQ(gpio.register_isr(12U, shahbaz::platform::GpioEdge::Rising, &count_callback, &calls),
              shahbaz::platform::GpioStatus::Ok);
    EXPECT_EQ(gpio.set_input_level(12U, true), shahbaz::platform::GpioStatus::Ok);
    EXPECT_EQ(calls, 1U);
    EXPECT_EQ(gpio.set_input_level(12U, true), shahbaz::platform::GpioStatus::Ok);
    EXPECT_EQ(calls, 1U);
    EXPECT_EQ(gpio.set_input_level(12U, false), shahbaz::platform::GpioStatus::Ok);
    EXPECT_EQ(calls, 1U);
    EXPECT_EQ(gpio.trigger_isr(12U), shahbaz::platform::GpioStatus::Ok);
    EXPECT_EQ(calls, 2U);
}
TEST(FakeGpio, RejectsIsrOnUnconfiguredOrOutputPin)
{
    shahbaz::test::FakeGpio gpio;
    std::uint32_t calls = 0U;
    EXPECT_EQ(gpio.register_isr(12U, shahbaz::platform::GpioEdge::Any, &count_callback, &calls),
              shahbaz::platform::GpioStatus::InvalidState);
    ASSERT_EQ(gpio.configure_output(10U), shahbaz::platform::GpioStatus::Ok);
    EXPECT_EQ(gpio.register_isr(10U, shahbaz::platform::GpioEdge::Any, &count_callback, &calls),
              shahbaz::platform::GpioStatus::InvalidState);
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
    EXPECT_EQ(storage.commit(), shahbaz::platform::StorageStatus::Ok);
}
TEST(FakeNvs, ReportsMissingKeysAndTypeMismatches)
{
    shahbaz::test::FakeNvs storage;
    std::uint32_t value = 0U;
    EXPECT_EQ(storage.read_u32("missing", value), shahbaz::platform::StorageStatus::NotFound);
    ASSERT_EQ(storage.write_float("typed", 2.0F), shahbaz::platform::StorageStatus::Ok);
    EXPECT_EQ(storage.read_u32("typed", value), shahbaz::platform::StorageStatus::InvalidArgument);
}
