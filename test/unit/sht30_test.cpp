#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "messages.hpp"
#include "shahbaz/drivers/sht30/SHT30.hpp"
#include "shahbaz/drivers/sht30/SHT30WorkItem.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/system/Crc.hpp"

namespace {

using shahbaz::drivers::sht30::SHT30;
using shahbaz::drivers::sht30::SHT30WorkItem;
using shahbaz::drivers::sht30::Status;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::uorb::TopicStatus;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;
using shahbaz::platform::I2cStatus;

class Sht30Bus final : public shahbaz::platform::I2cBus {
public:
    [[nodiscard]] I2cStatus write(
        const std::uint8_t address,
        const std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t timeout_us) noexcept override
    {
        if (address > 0x7FU || data == nullptr || length == 0U || length > last_write.size()) {
            return I2cStatus::InvalidArgument;
        }
        last_address = address;
        last_timeout_us = timeout_us;
        last_write_length = length;
        for (std::size_t i = 0U; i < length; ++i) {
            last_write[i] = data[i];
        }
        ++write_count;
        return consume_status();
    }

    [[nodiscard]] I2cStatus read(
        const std::uint8_t address,
        std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t timeout_us) noexcept override
    {
        if (address > 0x7FU || data == nullptr || length != response.size()) {
            return I2cStatus::InvalidArgument;
        }
        last_address = address;
        last_timeout_us = timeout_us;
        ++read_count;
        const I2cStatus status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        for (std::size_t i = 0U; i < response.size(); ++i) {
            data[i] = response[i];
        }
        return I2cStatus::Ok;
    }

    [[nodiscard]] I2cStatus write_read(
        const std::uint8_t address,
        const std::uint8_t* tx_data,
        const std::size_t tx_length,
        std::uint8_t* rx_data,
        const std::size_t rx_length,
        const std::uint32_t timeout_us) noexcept override
    {
        (void)address;
        (void)tx_data;
        (void)tx_length;
        (void)rx_data;
        (void)rx_length;
        (void)timeout_us;
        return I2cStatus::InvalidArgument;
    }

    void set_response(const std::array<std::uint8_t, 6U>& bytes) noexcept
    {
        response = bytes;
    }

    void set_next_status(const I2cStatus status) noexcept
    {
        next_status = status;
    }

    [[nodiscard]] I2cStatus consume_status() noexcept
    {
        const I2cStatus status = next_status;
        next_status = I2cStatus::Ok;
        return status;
    }

    std::array<std::uint8_t, 4U> last_write{};
    std::array<std::uint8_t, 6U> response{};
    std::size_t last_write_length{0U};
    std::uint8_t last_address{0U};
    std::uint32_t last_timeout_us{0U};
    std::uint32_t write_count{0U};
    std::uint32_t read_count{0U};
    I2cStatus next_status{I2cStatus::Ok};
};

std::array<std::uint8_t, 6U> make_frame(
    const std::uint16_t raw_temperature,
    const std::uint16_t raw_humidity) noexcept
{
    std::array<std::uint8_t, 6U> bytes{};
    bytes[0U] = static_cast<std::uint8_t>(raw_temperature >> 8U);
    bytes[1U] = static_cast<std::uint8_t>(raw_temperature);
    bytes[2U] = shahbaz::system::crc8_sht30(bytes.data(), 2U);
    bytes[3U] = static_cast<std::uint8_t>(raw_humidity >> 8U);
    bytes[4U] = static_cast<std::uint8_t>(raw_humidity);
    bytes[5U] = shahbaz::system::crc8_sht30(bytes.data() + 3U, 2U);
    return bytes;
}

shahbaz::platform::hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<shahbaz::test::FakeClock*>(context)->now();
}

bool run_next_due(shahbaz::test::FakeClock& clock, WorkQueue& queue)
{
    shahbaz::platform::hrt_abstime due = 0U;
    if (!queue.next_due(due)) {
        return false;
    }
    if (due > clock.now()) {
        clock.advance_us(due - clock.now());
    }
    return queue.run_one(clock.now());
}

struct CallbackCapture final {
    std::uint32_t calls{0U};
    shahbaz::msg::SensorHygrometer last{};
};

void capture_sample(
    void* context,
    const shahbaz::msg::SensorHygrometer& sample) noexcept
{
    auto* const capture = static_cast<CallbackCapture*>(context);
    ++capture->calls;
    capture->last = sample;
}

} // namespace

TEST(SHT30, StartsHighRepeatabilitySingleShotWithClockStretchingDisabled)
{
    Sht30Bus bus;
    SHT30 sensor{bus};

    ASSERT_EQ(sensor.start_measurement(), Status::Ok);
    EXPECT_EQ(bus.write_count, 1U);
    EXPECT_EQ(bus.last_address, 0x44U);
    EXPECT_EQ(bus.last_write_length, 2U);
    EXPECT_EQ(bus.last_write[0U], 0x24U);
    EXPECT_EQ(bus.last_write[1U], 0x00U);
    EXPECT_EQ(bus.last_timeout_us, SHT30::kDefaultTimeoutUs);
    EXPECT_EQ(sensor.address(), 0x44U);
}

TEST(SHT30, SupportsDefaultAndAlternateSevenBitAddressesAndRejectsInvalidConfiguration)
{
    Sht30Bus bus;
    SHT30 default_address{bus};
    SHT30 alternate_address{bus, 0x45U};
    SHT30 invalid_address{bus, 0x46U};
    SHT30 invalid_timeout{bus, 0x44U, 0U};

    EXPECT_TRUE(default_address.configuration_valid());
    EXPECT_TRUE(alternate_address.configuration_valid());
    EXPECT_EQ(alternate_address.start_measurement(), Status::Ok);
    EXPECT_EQ(bus.last_address, 0x45U);
    EXPECT_FALSE(invalid_address.configuration_valid());
    EXPECT_FALSE(invalid_timeout.configuration_valid());
    EXPECT_EQ(invalid_address.start_measurement(), Status::InvalidArgument);
    EXPECT_EQ(invalid_timeout.start_measurement(), Status::InvalidArgument);
    EXPECT_EQ(bus.write_count, 1U);
}

TEST(SHT30, ConvertsDatasheetRawVectorToCelsiusAndRelativeHumidity)
{
    // Sensirion linear conversion: 0x6666 -> 25 °C; 0x8000 -> about 50 %RH.
    const auto bytes = make_frame(0x6666U, 0x8000U);
    shahbaz::msg::SensorHygrometer sample{};

    ASSERT_EQ(SHT30::decode(bytes.data(), 1234U, sample), Status::Ok);
    EXPECT_TRUE(sample.valid);
    EXPECT_NEAR(sample.temperature_c, 25.0F, 0.05F);
    EXPECT_NEAR(sample.humidity_rh, 50.0F, 0.1F);
    EXPECT_EQ(sample.timestamp, 1234U);
    EXPECT_EQ(sample.timestamp_sample, 1234U);
}

TEST(SHT30, RejectsTemperatureAndHumidityCrcFailuresAndClearsOutput)
{
    auto bytes = make_frame(0x6666U, 0x8000U);
    shahbaz::msg::SensorHygrometer sample{};

    bytes[2U] ^= 0x01U;
    EXPECT_EQ(SHT30::decode(bytes.data(), 10U, sample), Status::CrcError);
    EXPECT_FALSE(sample.valid);
    EXPECT_TRUE(std::isnan(sample.temperature_c));
    EXPECT_TRUE(std::isnan(sample.humidity_rh));

    bytes = make_frame(0x6666U, 0x8000U);
    bytes[5U] ^= 0x01U;
    EXPECT_EQ(SHT30::decode(bytes.data(), 11U, sample), Status::CrcError);
    EXPECT_FALSE(sample.valid);
    EXPECT_TRUE(std::isnan(sample.temperature_c));
    EXPECT_TRUE(std::isnan(sample.humidity_rh));
}

TEST(SHT30, ConvertsHumidityBoundaryValuesToZeroAndOneHundredPercent)
{
    shahbaz::msg::SensorHygrometer sample{};
    const auto dry = make_frame(0x6666U, 0x0000U);
    const auto saturated = make_frame(0x6666U, 0xFFFFU);

    ASSERT_EQ(SHT30::decode(dry.data(), 1U, sample), Status::Ok);
    EXPECT_TRUE(sample.valid);
    EXPECT_FLOAT_EQ(sample.humidity_rh, 0.0F);

    ASSERT_EQ(SHT30::decode(saturated.data(), 2U, sample), Status::Ok);
    EXPECT_TRUE(sample.valid);
    EXPECT_FLOAT_EQ(sample.humidity_rh, 100.0F);
}

TEST(SHT30, UsesSharedSensirionCrcAndCountsNackAndCrcErrors)
{
    constexpr std::uint8_t check_vector[2U]{0xBEU, 0xEFU};
    EXPECT_EQ(shahbaz::system::crc8_sht30(check_vector, 2U), 0x92U);

    Sht30Bus bus;
    SHT30 sensor{bus};
    bus.set_next_status(I2cStatus::Nack);
    EXPECT_EQ(sensor.start_measurement(), Status::BusError);
    EXPECT_EQ(sensor.error_count(), 1U);

    auto bytes = make_frame(0x6666U, 0x8000U);
    bytes[2U] ^= 0x80U;
    bus.set_response(bytes);
    shahbaz::msg::SensorHygrometer sample{};
    EXPECT_EQ(sensor.read(sample, 20U), Status::CrcError);
    EXPECT_FALSE(sample.valid);
    EXPECT_TRUE(std::isnan(sample.temperature_c));
    EXPECT_EQ(sensor.error_count(), 2U);

    bus.set_next_status(I2cStatus::Nack);
    EXPECT_EQ(sensor.read(sample, 21U), Status::BusError);
    EXPECT_FALSE(sample.valid);
    EXPECT_EQ(sensor.error_count(), 3U);
}

TEST(SHT30WorkItem, WaitsForConversionDeadlineAndPublishesToUorb)
{
    Sht30Bus bus;
    bus.set_response(make_frame(0x6666U, 0x8000U));
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    shahbaz::test::HostMutex topic_data_mutex;
    shahbaz::test::HostMutex topic_callback_mutex;
    WorkQueue queue{queue_mutex};
    SHT30 sensor{bus};
    Topic<shahbaz::msg::SensorHygrometer> topic{
        shahbaz::msg::TopicId::SensorHygrometer, topic_data_mutex, topic_callback_mutex};
    SHT30WorkItem worker{queue, sensor, &fake_now, &clock, topic};

    shahbaz::msg::SensorHygrometer sample{};
    std::uint64_t generation = 0U;
    EXPECT_EQ(topic.copy(sample, generation), TopicStatus::NotPublished);

    ASSERT_EQ(worker.start(), Status::Ok);
    EXPECT_EQ(worker.state(), SHT30WorkItem::State::WaitingForConversion);
    EXPECT_EQ(bus.write_count, 1U);
    EXPECT_FALSE(queue.run_one(SHT30WorkItem::kConversionDelayUs - 1U));
    EXPECT_EQ(topic.copy(sample, generation), TopicStatus::NotPublished);

    ASSERT_TRUE(run_next_due(clock, queue));
    ASSERT_EQ(topic.copy(sample, generation), TopicStatus::Ok);
    EXPECT_TRUE(sample.valid);
    EXPECT_NEAR(sample.temperature_c, 25.0F, 0.05F);
    EXPECT_NEAR(sample.humidity_rh, 50.0F, 0.1F);
    EXPECT_EQ(sample.timestamp_sample, 0U);
    EXPECT_EQ(sample.timestamp, SHT30WorkItem::kConversionDelayUs);
    EXPECT_EQ(worker.successful_samples(), 1U);
    EXPECT_EQ(worker.state(), SHT30WorkItem::State::WaitingForNextMeasurement);

    shahbaz::platform::hrt_abstime next_due = 0U;
    ASSERT_TRUE(queue.next_due(next_due));
    EXPECT_EQ(next_due, SHT30WorkItem::kDefaultSamplePeriodUs);
    EXPECT_EQ(worker.stop(), WorkQueueStatus::Ok);
    EXPECT_EQ(worker.state(), SHT30WorkItem::State::Stopped);
}

TEST(SHT30WorkItem, CrcFailurePublishesInvalidThenRecoversOnTheNextSample)
{
    Sht30Bus bus;
    auto bad_frame = make_frame(0x6666U, 0x8000U);
    bad_frame[5U] ^= 0x01U;
    bus.set_response(bad_frame);
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    shahbaz::test::HostMutex topic_data_mutex;
    shahbaz::test::HostMutex topic_callback_mutex;
    WorkQueue queue{queue_mutex};
    SHT30 sensor{bus};
    Topic<shahbaz::msg::SensorHygrometer> topic{
        shahbaz::msg::TopicId::SensorHygrometer, topic_data_mutex, topic_callback_mutex};
    SHT30WorkItem worker{queue, sensor, &fake_now, &clock, topic};

    ASSERT_EQ(worker.start(), Status::Ok);
    ASSERT_TRUE(run_next_due(clock, queue));

    shahbaz::msg::SensorHygrometer sample{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(topic.copy(sample, generation), TopicStatus::Ok);
    EXPECT_FALSE(sample.valid);
    EXPECT_TRUE(std::isnan(sample.temperature_c));
    EXPECT_TRUE(std::isnan(sample.humidity_rh));
    EXPECT_EQ(sensor.error_count(), 1U);
    EXPECT_EQ(worker.last_status(), Status::CrcError);
    EXPECT_EQ(worker.successful_samples(), 0U);

    bus.set_response(make_frame(0x6666U, 0x8000U));
    ASSERT_TRUE(run_next_due(clock, queue)); // Starts the next single-shot conversion.
    EXPECT_EQ(worker.state(), SHT30WorkItem::State::WaitingForConversion);
    ASSERT_TRUE(run_next_due(clock, queue)); // Reads the completed conversion.

    ASSERT_EQ(topic.copy(sample, generation), TopicStatus::Ok);
    EXPECT_TRUE(sample.valid);
    EXPECT_NEAR(sample.temperature_c, 25.0F, 0.05F);
    EXPECT_EQ(worker.successful_samples(), 1U);
    EXPECT_EQ(worker.last_status(), Status::Ok);
}

TEST(SHT30WorkItem, ReadNackPublishesInvalidSampleAndRetries)
{
    Sht30Bus bus;
    bus.set_response(make_frame(0x6666U, 0x8000U));
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    WorkQueue queue{queue_mutex};
    SHT30 sensor{bus};
    CallbackCapture capture{};
    SHT30WorkItem worker{
        queue, sensor, &fake_now, &clock, &capture_sample, &capture};

    ASSERT_EQ(worker.start(), Status::Ok);
    bus.set_next_status(I2cStatus::Nack);
    ASSERT_TRUE(run_next_due(clock, queue));
    ASSERT_EQ(capture.calls, 1U);
    EXPECT_FALSE(capture.last.valid);
    EXPECT_TRUE(std::isnan(capture.last.temperature_c));
    EXPECT_EQ(worker.last_status(), Status::BusError);
    EXPECT_EQ(sensor.error_count(), 1U);

    ASSERT_TRUE(run_next_due(clock, queue)); // Starts a retry measurement.
    ASSERT_TRUE(run_next_due(clock, queue)); // Reads the retry result.
    ASSERT_EQ(capture.calls, 2U);
    EXPECT_TRUE(capture.last.valid);
    EXPECT_NEAR(capture.last.temperature_c, 25.0F, 0.05F);
    EXPECT_EQ(worker.successful_samples(), 1U);
    EXPECT_EQ(worker.stop(), WorkQueueStatus::Ok);
}

TEST(SHT30WorkItem, RejectsMissingClockPublisherAndTooShortPeriod)
{
    Sht30Bus bus;
    SHT30 sensor{bus};
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    WorkQueue queue{queue_mutex};

    SHT30WorkItem no_publisher{queue, sensor, &fake_now, &clock, nullptr};
    EXPECT_EQ(no_publisher.start(), Status::InvalidArgument);

    SHT30WorkItem no_clock{
        queue, sensor, nullptr, &clock, &capture_sample, nullptr};
    EXPECT_EQ(no_clock.start(), Status::InvalidArgument);

    SHT30WorkItem too_fast{
        queue, sensor, &fake_now, &clock, &capture_sample, nullptr,
        SHT30WorkItem::kConversionDelayUs - 1U};
    EXPECT_EQ(too_fast.start(), Status::InvalidArgument);
}

TEST(SHT30WorkItem, StartNackFailsClosedWithoutSchedulingConversion)
{
    Sht30Bus bus;
    bus.set_next_status(I2cStatus::Nack);
    SHT30 sensor{bus};
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    WorkQueue queue{queue_mutex};
    CallbackCapture capture{};
    SHT30WorkItem worker{
        queue, sensor, &fake_now, &clock, &capture_sample, &capture};

    EXPECT_EQ(worker.start(), Status::BusError);
    EXPECT_EQ(worker.state(), SHT30WorkItem::State::Fault);
    EXPECT_FALSE(worker.started());
    EXPECT_EQ(queue.size(), 0U);
    EXPECT_EQ(sensor.error_count(), 1U);
    EXPECT_EQ(capture.calls, 0U);
}
