#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "messages.hpp"
#include "shahbaz/drivers/ms5611/MS5611.hpp"
#include "shahbaz/drivers/ms5611/MS5611WorkItem.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"

namespace {

using shahbaz::drivers::ms5611::MS5611;
using shahbaz::drivers::ms5611::MS5611WorkItem;
using shahbaz::drivers::ms5611::Oversampling;
using shahbaz::drivers::ms5611::Reading;
using shahbaz::drivers::ms5611::Status;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::uorb::TopicStatus;
using shahbaz::platform::I2cStatus;

std::array<std::uint16_t, 8U> make_prom()
{
    std::array<std::uint16_t, 8U> prom{
        0U, 40127U, 36924U, 23317U, 23282U, 33464U, 28312U, 0U};
    prom[7U] = MS5611::crc4(prom);
    return prom;
}

class Ms5611Bus final : public shahbaz::platform::I2cBus {
public:
    Ms5611Bus() noexcept : prom(make_prom()) {}

    I2cStatus write(
        const std::uint8_t address,
        const std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t) noexcept override
    {
        const I2cStatus status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        if (address > 0x7FU || data == nullptr || length != 1U) {
            return I2cStatus::InvalidArgument;
        }
        record_command(address, data[0U]);
        if (data[0U] == MS5611::kResetCommand) {
            ++reset_count;
        } else if ((data[0U] & 0xF0U) == 0x50U ||
                   (data[0U] & 0xF0U) == 0x40U) {
            active_conversion = data[0U];
        }
        return I2cStatus::Ok;
    }

    I2cStatus read(
        const std::uint8_t address,
        std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t) noexcept override
    {
        if (address > 0x7FU || (length != 0U && data == nullptr)) {
            return I2cStatus::InvalidArgument;
        }
        const I2cStatus status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        for (std::size_t i = 0U; i < length; ++i) {
            data[i] = 0U;
        }
        return I2cStatus::Ok;
    }

    I2cStatus write_read(
        const std::uint8_t address,
        const std::uint8_t* tx_data,
        const std::size_t tx_length,
        std::uint8_t* rx_data,
        const std::size_t rx_length,
        const std::uint32_t) noexcept override
    {
        const I2cStatus status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        if (address > 0x7FU || tx_data == nullptr || tx_length != 1U ||
            rx_data == nullptr || rx_length == 0U) {
            return I2cStatus::InvalidArgument;
        }

        const std::uint8_t command = tx_data[0U];
        record_command(address, command);
        if (command >= 0xA0U && command <= 0xAEU &&
            (command & 0x01U) == 0U && rx_length == 2U) {
            const std::size_t word = static_cast<std::size_t>((command - 0xA0U) / 2U);
            rx_data[0U] = static_cast<std::uint8_t>(prom[word] >> 8U);
            rx_data[1U] = static_cast<std::uint8_t>(prom[word] & 0xFFU);
            ++prom_reads;
            return I2cStatus::Ok;
        }
        if (command == MS5611::kAdcReadCommand && rx_length == 3U) {
            const std::uint32_t value = (active_conversion & 0xF0U) == 0x50U
                ? d2_adc
                : d1_adc;
            rx_data[0U] = static_cast<std::uint8_t>(value >> 16U);
            rx_data[1U] = static_cast<std::uint8_t>(value >> 8U);
            rx_data[2U] = static_cast<std::uint8_t>(value);
            ++adc_reads;
            return I2cStatus::Ok;
        }
        return I2cStatus::BusError;
    }

    void set_next_status(const I2cStatus status) noexcept
    {
        next_status = status;
    }

    void record_command(const std::uint8_t address, const std::uint8_t command) noexcept
    {
        last_address = address;
        last_command = command;
        if (command_count < commands.size()) {
            commands[command_count++] = command;
        }
    }

    I2cStatus consume_status() noexcept
    {
        const I2cStatus result = next_status;
        next_status = I2cStatus::Ok;
        return result;
    }

    std::array<std::uint16_t, 8U> prom{};
    std::array<std::uint8_t, 64U> commands{};
    std::size_t command_count{0U};
    std::uint8_t last_address{0U};
    std::uint8_t last_command{0U};
    std::uint8_t active_conversion{0U};
    std::uint32_t d1_adc{9085466U};
    std::uint32_t d2_adc{8569150U};
    std::uint32_t reset_count{0U};
    std::uint32_t prom_reads{0U};
    std::uint32_t adc_reads{0U};
    I2cStatus next_status{I2cStatus::Ok};
};

shahbaz::platform::hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<shahbaz::test::FakeClock*>(context)->now();
}

struct SampleCapture final {
    std::uint32_t calls{0U};
    shahbaz::msg::SensorBaro last{};
};

void capture_sample(
    void* context,
    const shahbaz::msg::SensorBaro& sample) noexcept
{
    auto* const capture = static_cast<SampleCapture*>(context);
    ++capture->calls;
    capture->last = sample;
}

void advance_and_run(
    shahbaz::test::FakeClock& clock,
    WorkQueue& queue,
    const std::uint64_t delta_us)
{
    clock.advance_us(delta_us);
    ASSERT_TRUE(queue.run_one(clock.now()));
}

} // namespace

TEST(MS5611, MatchesDatasheetReferenceVector)
{
    const auto prom = make_prom();
    Reading output{};
    ASSERT_EQ(
        MS5611::calculate_compensation(prom, 9085466U, 8569150U, output),
        Status::Ok);
    EXPECT_TRUE(output.valid);
    EXPECT_NEAR(output.temperature_c, 20.07F, 0.05F);
    EXPECT_NEAR(output.pressure_pa, 100009.0F, 5.0F);
}

TEST(MS5611, AppliesSecondOrderCorrectionBelowTwentyDegrees)
{
    const auto prom = make_prom();
    Reading output{};
    ASSERT_EQ(
        MS5611::calculate_compensation(prom, 9085466U, 8418000U, output),
        Status::Ok);
    EXPECT_TRUE(output.valid);
    EXPECT_NEAR(output.temperature_c, 14.88F, 0.05F);
    EXPECT_NEAR(output.pressure_pa, 99005.0F, 5.0F);
}

TEST(MS5611, AppliesAdditionalColdCorrectionBelowMinusFifteenDegrees)
{
    const auto prom = make_prom();
    Reading output{};
    ASSERT_EQ(
        MS5611::calculate_compensation(prom, 9085466U, 7400000U, output),
        Status::Ok);
    EXPECT_TRUE(output.valid);
    EXPECT_NEAR(output.temperature_c, -25.70F, 0.05F);
    EXPECT_NEAR(output.pressure_pa, 90942.0F, 5.0F);
}

TEST(MS5611, ReadsPromAndSupportsAlternateAddress)
{
    Ms5611Bus bus;
    MS5611 sensor{bus, MS5611::kAlternateAddress};
    ASSERT_EQ(sensor.read_prom(), Status::Ok);
    EXPECT_TRUE(sensor.initialized());
    EXPECT_EQ(sensor.address(), 0x76U);
    EXPECT_EQ(bus.prom_reads, 8U);
    EXPECT_EQ(bus.last_address, 0x76U);
    EXPECT_EQ(sensor.start_temperature(), Status::Ok);
    EXPECT_EQ(bus.last_command, 0x54U);
    EXPECT_EQ(sensor.start_pressure(Oversampling::Osr2048), Status::Ok);
    EXPECT_EQ(bus.last_command, 0x46U);
}

TEST(MS5611, RejectsInvalidPromCrcAndClearsCalibration)
{
    Ms5611Bus bus;
    bus.prom[3U] ^= 0x0001U;
    MS5611 sensor{bus};
    EXPECT_EQ(sensor.read_prom(), Status::BadCrc);
    EXPECT_FALSE(sensor.initialized());
    EXPECT_EQ(sensor.start_temperature(), Status::NotInitialized);
}

TEST(MS5611, RejectsPromNackAndDoesNotCommitPartialCalibration)
{
    Ms5611Bus bus;
    MS5611 sensor{bus};
    bus.set_next_status(I2cStatus::Nack);
    EXPECT_EQ(sensor.read_prom(), Status::BusError);
    EXPECT_FALSE(sensor.initialized());
}

TEST(MS5611, RejectsZeroAdcAndNackWithoutReturningAValue)
{
    Ms5611Bus bus;
    MS5611 sensor{bus};
    ASSERT_EQ(sensor.read_prom(), Status::Ok);
    ASSERT_EQ(sensor.start_temperature(), Status::Ok);

    bus.d2_adc = 0U;
    std::uint32_t value = 123U;
    EXPECT_EQ(sensor.read_adc(value), Status::InvalidData);
    EXPECT_EQ(value, 0U);

    bus.d2_adc = 8569150U;
    bus.set_next_status(I2cStatus::Nack);
    value = 456U;
    EXPECT_EQ(sensor.read_adc(value), Status::BusError);
    EXPECT_EQ(value, 0U);
}

TEST(MS5611, RejectsInvalidSamplesAndClearsOutput)
{
    const auto prom = make_prom();
    Reading output{1.0F, 2.0F, true};
    EXPECT_EQ(
        MS5611::calculate_compensation(prom, 0U, 8569150U, output),
        Status::InvalidData);
    EXPECT_FALSE(output.valid);
    EXPECT_EQ(
        MS5611::calculate_compensation(prom, 0x1000000U, 8569150U, output),
        Status::InvalidData);
    EXPECT_FALSE(output.valid);
}

TEST(MS5611, UsesDatasheetConversionCommandsAndDelays)
{
    EXPECT_EQ(MS5611::temperature_command(Oversampling::Osr1024), 0x54U);
    EXPECT_EQ(MS5611::pressure_command(Oversampling::Osr1024), 0x44U);
    EXPECT_EQ(MS5611::temperature_command(Oversampling::Osr2048), 0x56U);
    EXPECT_EQ(MS5611::pressure_command(Oversampling::Osr2048), 0x46U);
    EXPECT_EQ(MS5611::conversion_delay_us(Oversampling::Osr1024), 2500U);
    EXPECT_EQ(MS5611::conversion_delay_us(Oversampling::Osr2048), 5000U);
}

TEST(MS5611WorkItem, RunsResetPromD2D1AndPublishesOneCompleteSample)
{
    Ms5611Bus bus;
    MS5611 sensor{bus};
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex mutex;
    WorkQueue queue{mutex};
    SampleCapture capture;
    MS5611WorkItem worker{
        queue, sensor, &fake_now, &clock, &capture_sample, &capture};

    ASSERT_EQ(worker.start(), Status::Ok);
    EXPECT_EQ(bus.reset_count, 1U);
    EXPECT_EQ(bus.last_command, MS5611::kResetCommand);
    EXPECT_EQ(worker.state(), MS5611WorkItem::State::WaitingForReset);
    EXPECT_FALSE(queue.run_one(clock.now()));

    advance_and_run(clock, queue, MS5611::kResetDelayUs);
    EXPECT_EQ(bus.prom_reads, 8U);
    EXPECT_EQ(bus.last_command, 0x54U);
    EXPECT_EQ(worker.state(), MS5611WorkItem::State::WaitingForTemperature);
    EXPECT_EQ(capture.calls, 0U);

    clock.advance_us(MS5611::conversion_delay_us(Oversampling::Osr1024) - 1U);
    EXPECT_FALSE(queue.run_one(clock.now()));
    advance_and_run(clock, queue, 1U);
    EXPECT_EQ(bus.last_command, 0x44U);
    EXPECT_EQ(bus.adc_reads, 1U);
    EXPECT_EQ(worker.state(), MS5611WorkItem::State::WaitingForPressure);
    EXPECT_EQ(capture.calls, 0U);

    clock.advance_us(MS5611::conversion_delay_us(Oversampling::Osr1024) - 1U);
    EXPECT_FALSE(queue.run_one(clock.now()));
    advance_and_run(clock, queue, 1U);
    EXPECT_EQ(capture.calls, 1U);
    EXPECT_TRUE(capture.last.valid);
    EXPECT_NEAR(capture.last.temperature_c, 20.07F, 0.05F);
    EXPECT_NEAR(capture.last.pressure_pa, 100009.0F, 5.0F);
    EXPECT_EQ(capture.last.timestamp, clock.now());
    EXPECT_EQ(capture.last.timestamp_sample, clock.now());
    EXPECT_EQ(worker.successful_samples(), 1U);
    EXPECT_EQ(worker.state(), MS5611WorkItem::State::WaitingForTemperature);
    EXPECT_EQ(bus.last_command, 0x54U);

    EXPECT_EQ(worker.stop(), WorkQueueStatus::Ok);
    EXPECT_EQ(worker.state(), MS5611WorkItem::State::Stopped);
}

TEST(MS5611WorkItem, PublishesSensorBaroDirectlyToUorb)
{
    Ms5611Bus bus;
    MS5611 sensor{bus};
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    shahbaz::test::HostMutex topic_data_mutex;
    shahbaz::test::HostMutex topic_callback_mutex;
    WorkQueue queue{queue_mutex};
    Topic<shahbaz::msg::SensorBaro> topic{
        shahbaz::msg::TopicId::SensorBaro, topic_data_mutex, topic_callback_mutex};
    MS5611WorkItem worker{queue, sensor, &fake_now, &clock, topic};

    shahbaz::msg::SensorBaro output{};
    std::uint64_t generation = 0U;
    EXPECT_EQ(topic.copy(output, generation), TopicStatus::NotPublished);
    ASSERT_EQ(worker.start(), Status::Ok);
    advance_and_run(clock, queue, MS5611::kResetDelayUs);
    advance_and_run(clock, queue, MS5611::conversion_delay_us(Oversampling::Osr1024));
    advance_and_run(clock, queue, MS5611::conversion_delay_us(Oversampling::Osr1024));

    ASSERT_EQ(topic.copy(output, generation), TopicStatus::Ok);
    EXPECT_TRUE(output.valid);
    EXPECT_NEAR(output.temperature_c, 20.07F, 0.05F);
    EXPECT_NEAR(output.pressure_pa, 100009.0F, 5.0F);
    EXPECT_EQ(worker.successful_samples(), 1U);
    EXPECT_EQ(worker.stop(), WorkQueueStatus::Ok);
}

TEST(MS5611WorkItem, BadPromDoesNotPublishToSensorBaroTopic)
{
    Ms5611Bus bus;
    bus.prom[1U] ^= 0x0001U;
    MS5611 sensor{bus};
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    shahbaz::test::HostMutex topic_data_mutex;
    shahbaz::test::HostMutex topic_callback_mutex;
    WorkQueue queue{queue_mutex};
    Topic<shahbaz::msg::SensorBaro> topic{
        shahbaz::msg::TopicId::SensorBaro, topic_data_mutex, topic_callback_mutex};
    MS5611WorkItem worker{queue, sensor, &fake_now, &clock, topic};

    ASSERT_EQ(worker.start(), Status::Ok);
    advance_and_run(clock, queue, MS5611::kResetDelayUs);
    shahbaz::msg::SensorBaro output{};
    std::uint64_t generation = 0U;
    EXPECT_EQ(topic.copy(output, generation), TopicStatus::NotPublished);
    EXPECT_EQ(worker.last_status(), Status::BadCrc);
}

TEST(MS5611WorkItem, BadPromNackAndZeroAdcNeverPublishAValidSample)
{
    {
        Ms5611Bus bus;
        bus.prom[2U] ^= 0x0001U;
        MS5611 sensor{bus};
        shahbaz::test::FakeClock clock;
        shahbaz::test::HostMutex mutex;
        WorkQueue queue{mutex};
        SampleCapture capture;
        MS5611WorkItem worker{queue, sensor, &fake_now, &clock, &capture_sample, &capture};
        ASSERT_EQ(worker.start(), Status::Ok);
        advance_and_run(clock, queue, MS5611::kResetDelayUs);
        EXPECT_EQ(worker.state(), MS5611WorkItem::State::Fault);
        EXPECT_EQ(worker.last_status(), Status::BadCrc);
        EXPECT_EQ(capture.calls, 0U);
    }
    {
        Ms5611Bus bus;
        MS5611 sensor{bus};
        shahbaz::test::FakeClock clock;
        shahbaz::test::HostMutex mutex;
        WorkQueue queue{mutex};
        SampleCapture capture;
        MS5611WorkItem worker{queue, sensor, &fake_now, &clock, &capture_sample, &capture};
        ASSERT_EQ(worker.start(), Status::Ok);
        advance_and_run(clock, queue, MS5611::kResetDelayUs);
        bus.set_next_status(I2cStatus::Nack);
        advance_and_run(clock, queue, MS5611::conversion_delay_us(Oversampling::Osr1024));
        EXPECT_EQ(worker.state(), MS5611WorkItem::State::Fault);
        EXPECT_EQ(worker.last_status(), Status::BusError);
        EXPECT_EQ(capture.calls, 0U);
    }
    {
        Ms5611Bus bus;
        bus.d2_adc = 0U;
        MS5611 sensor{bus};
        shahbaz::test::FakeClock clock;
        shahbaz::test::HostMutex mutex;
        WorkQueue queue{mutex};
        SampleCapture capture;
        MS5611WorkItem worker{queue, sensor, &fake_now, &clock, &capture_sample, &capture};
        ASSERT_EQ(worker.start(), Status::Ok);
        advance_and_run(clock, queue, MS5611::kResetDelayUs);
        advance_and_run(clock, queue, MS5611::conversion_delay_us(Oversampling::Osr1024));
        EXPECT_EQ(worker.state(), MS5611WorkItem::State::Fault);
        EXPECT_EQ(worker.last_status(), Status::InvalidData);
        EXPECT_EQ(capture.calls, 0U);
    }
}
