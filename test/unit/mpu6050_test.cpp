#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/drivers/mpu6050/MPU6050.hpp"
#include "shahbaz/drivers/mpu6050/MPU6050WorkItem.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"

namespace {

using shahbaz::drivers::mpu6050::MPU6050;
using shahbaz::drivers::mpu6050::MPU6050WorkItem;
using shahbaz::drivers::mpu6050::Status;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;
using shahbaz::platform::GpioStatus;
using shahbaz::platform::I2cStatus;
using shahbaz::platform::hrt_abstime;

struct RegisterWrite final {
    std::uint8_t reg{0U};
    std::uint8_t value{0U};
};

class MpuBus final : public shahbaz::platform::I2cBus {
public:
    I2cStatus write(
        const std::uint8_t,
        const std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t) noexcept override
    {
        const I2cStatus status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        if (data == nullptr || length != 2U || write_count >= writes.size()) {
            return I2cStatus::InvalidArgument;
        }
        writes[write_count++] = {data[0U], data[1U]};
        return I2cStatus::Ok;
    }

    I2cStatus read(
        const std::uint8_t,
        std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t) noexcept override
    {
        const I2cStatus status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        if (data == nullptr || length == 0U) {
            return I2cStatus::InvalidArgument;
        }
        for (std::size_t i = 0U; i < length; ++i) {
            data[i] = i < sample.size() ? sample[i] : 0U;
        }
        return I2cStatus::Ok;
    }

    I2cStatus write_read(
        const std::uint8_t,
        const std::uint8_t* tx_data,
        const std::size_t tx_length,
        std::uint8_t* out,
        const std::size_t length,
        const std::uint32_t) noexcept override
    {
        const I2cStatus status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        if (tx_data == nullptr || tx_length != 1U || out == nullptr || length == 0U) {
            return I2cStatus::InvalidArgument;
        }

        if (tx_data[0U] == 0x75U && length == 1U) {
            out[0U] = identity;
            return I2cStatus::Ok;
        }
        if (tx_data[0U] == 0x3BU && length == sample.size()) {
            ++burst_reads;
            for (std::size_t i = 0U; i < length; ++i) {
                out[i] = sample[i];
            }
            return I2cStatus::Ok;
        }
        return I2cStatus::BusError;
    }

    void set_next_status(const I2cStatus status) noexcept { next_status = status; }

    std::array<RegisterWrite, 16U> writes{};
    std::size_t write_count{0U};
    std::uint32_t burst_reads{0U};
    std::array<std::uint8_t, 14U> sample{};
    std::uint8_t identity{0x68U};
    I2cStatus next_status{I2cStatus::Ok};

private:
    I2cStatus consume_status() noexcept
    {
        const I2cStatus result = next_status;
        next_status = I2cStatus::Ok;
        return result;
    }
};

void set_word(
    std::array<std::uint8_t, 14U>& bytes,
    const std::size_t offset,
    const std::int16_t value) noexcept
{
    const auto bits = static_cast<std::uint16_t>(value);
    bytes[offset] = static_cast<std::uint8_t>(bits >> 8U);
    bytes[offset + 1U] = static_cast<std::uint8_t>(bits);
}

hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<shahbaz::test::FakeClock*>(context)->now();
}

struct SampleCapture final {
    std::uint32_t calls{0U};
    shahbaz::msg::SensorAccel accel{};
    shahbaz::msg::SensorGyro gyro{};
    float temperature_c{0.0F};
};

void capture_sample(
    void* context,
    const shahbaz::msg::SensorAccel& accel,
    const shahbaz::msg::SensorGyro& gyro,
    const float temperature_c) noexcept
{
    auto* const capture = static_cast<SampleCapture*>(context);
    ++capture->calls;
    capture->accel = accel;
    capture->gyro = gyro;
    capture->temperature_c = temperature_c;
}

} // namespace

TEST(MPU6050, InitializesExpectedRegisterSequenceAndParsesCoherentBurst)
{
    MpuBus bus;
    shahbaz::test::FakeGpio gpio;
    shahbaz::test::HostIsrCriticalSection isr_critical;
    MPU6050 imu{bus, &gpio, 12U, MPU6050::kDefaultAddress, &isr_critical};

    ASSERT_EQ(imu.init(), Status::Ok);
    ASSERT_EQ(bus.write_count, 7U);
    EXPECT_EQ(bus.writes[0U].reg, 0x6BU);
    EXPECT_EQ(bus.writes[0U].value, 0x01U);
    EXPECT_EQ(bus.writes[1U].reg, 0x19U);
    EXPECT_EQ(bus.writes[1U].value, 0U); // 1 kHz output with DLPF enabled.
    EXPECT_EQ(bus.writes[2U].reg, 0x1AU);
    EXPECT_EQ(bus.writes[2U].value, 0x03U);
    EXPECT_EQ(bus.writes[3U].value, 0x18U); // ±2000 deg/s.
    EXPECT_EQ(bus.writes[4U].value, 0x10U); // ±8 g.
    EXPECT_EQ(bus.writes[5U].reg, 0x37U);
    EXPECT_EQ(bus.writes[6U].reg, 0x38U);

    set_word(bus.sample, 0U, 1024);
    set_word(bus.sample, 2U, -1024);
    set_word(bus.sample, 4U, 4096);
    set_word(bus.sample, 6U, 340);
    set_word(bus.sample, 8U, 164);
    set_word(bus.sample, 10U, -164);
    set_word(bus.sample, 12U, 0);

    shahbaz::msg::SensorAccel accel{};
    shahbaz::msg::SensorGyro gyro{};
    float temperature_c = 0.0F;
    ASSERT_EQ(imu.read_sample(accel, gyro, temperature_c, 1234U), Status::Ok);
    EXPECT_TRUE(accel.valid);
    EXPECT_TRUE(gyro.valid);
    EXPECT_NEAR(accel.xyz_m_s2[0U], 1024.0F * 9.80665F / 4096.0F, 0.001F);
    EXPECT_NEAR(accel.xyz_m_s2[1U], -1024.0F * 9.80665F / 4096.0F, 0.001F);
    EXPECT_NEAR(accel.xyz_m_s2[2U], 9.80665F, 0.001F);
    EXPECT_NEAR(gyro.xyz_rad_s[0U], 0.1745329F, 0.0001F);
    EXPECT_NEAR(gyro.xyz_rad_s[1U], -0.1745329F, 0.0001F);
    EXPECT_NEAR(temperature_c, 37.53F, 0.001F);
    EXPECT_EQ(accel.timestamp_sample, 1234U);
    EXPECT_EQ(gyro.timestamp_sample, 1234U);

    ASSERT_EQ(gpio.trigger_isr(12U), GpioStatus::Ok);
    EXPECT_TRUE(imu.data_ready());
    EXPECT_EQ(imu.deinit(), Status::Ok);
    EXPECT_FALSE(imu.data_ready());
    EXPECT_EQ(gpio.trigger_isr(12U), GpioStatus::InvalidState);
}

TEST(MPU6050, RejectsWrongIdentityWithoutConfiguringAndKeepsNackOutputsInvalid)
{
    MpuBus bus;
    bus.identity = 0x70U;
    MPU6050 wrong_device{bus};
    EXPECT_EQ(wrong_device.init(), Status::WrongIdentity);
    EXPECT_EQ(wrong_device.error_count(), 1U);
    EXPECT_EQ(bus.write_count, 0U);

    bus.identity = 0x68U;
    MPU6050 imu{bus};
    ASSERT_EQ(imu.init(), Status::Ok);
    bus.set_next_status(I2cStatus::Nack);

    shahbaz::msg::SensorAccel accel{};
    shahbaz::msg::SensorGyro gyro{};
    float temperature_c = 0.0F;
    EXPECT_EQ(imu.read_sample(accel, gyro, temperature_c, 2000U), Status::BusError);
    EXPECT_FALSE(accel.valid);
    EXPECT_FALSE(gyro.valid);
    EXPECT_TRUE(std::isnan(temperature_c));
    EXPECT_EQ(imu.error_count(), 1U);
}

TEST(MPU6050, MarksFullScaleSamplesAsClipped)
{
    MpuBus bus;
    MPU6050 imu{bus};
    ASSERT_EQ(imu.init(), Status::Ok);

    set_word(bus.sample, 0U, INT16_MAX);
    set_word(bus.sample, 8U, INT16_MIN);

    shahbaz::msg::SensorAccel accel{};
    shahbaz::msg::SensorGyro gyro{};
    ASSERT_EQ(imu.read_sample(accel, gyro, 3000U), Status::Ok);
    EXPECT_TRUE(accel.clipping);
    EXPECT_TRUE(gyro.clipping);
    EXPECT_TRUE(accel.valid);
    EXPECT_TRUE(gyro.valid);
}

TEST(MPU6050WorkItem, RoutesDrdyToI2cQueueAndUsesPeriodicFallback)
{
    MpuBus bus;
    shahbaz::test::FakeGpio gpio;
    shahbaz::test::HostIsrCriticalSection isr_critical;
    MPU6050 imu{bus, &gpio, 12U, MPU6050::kDefaultAddress, &isr_critical};
    ASSERT_EQ(imu.init(), Status::Ok);

    set_word(bus.sample, 4U, 4096);
    set_word(bus.sample, 8U, 164);

    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex, &isr_critical};
    shahbaz::test::HostTaskNotify wakeup;
    ASSERT_EQ(queue.attach_wakeup(wakeup), WorkQueueStatus::Ok);

    SampleCapture capture;
    MPU6050WorkItem worker{
        queue, imu, &fake_now, &clock, &capture_sample, &capture};
    ASSERT_EQ(worker.start(), WorkQueueStatus::Ok);

    ASSERT_EQ(gpio.trigger_isr(12U), GpioStatus::Ok);
    EXPECT_TRUE(imu.data_ready());
    EXPECT_EQ(wakeup.isr_notification_count(), 1U);
    EXPECT_EQ(bus.burst_reads, 0U);
    EXPECT_EQ(capture.calls, 0U); // ISR must not perform I2C or publish.
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_EQ(bus.burst_reads, 1U);
    EXPECT_FALSE(imu.data_ready());
    EXPECT_EQ(worker.successful_samples(), 1U);
    ASSERT_EQ(capture.calls, 1U);
    EXPECT_TRUE(capture.accel.valid);
    EXPECT_TRUE(capture.gyro.valid);
    EXPECT_NEAR(capture.accel.xyz_m_s2[2U], 9.80665F, 0.001F);

    // No new interrupt: the periodic deadline still services the device.
    clock.advance_us(MPU6050WorkItem::kFallbackIntervalUs);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_EQ(worker.successful_samples(), 2U);
    EXPECT_EQ(capture.calls, 2U);

    EXPECT_EQ(imu.deinit(), Status::Ok);
    EXPECT_EQ(worker.stop(), WorkQueueStatus::Ok);
    queue.detach_wakeup(wakeup);
}
