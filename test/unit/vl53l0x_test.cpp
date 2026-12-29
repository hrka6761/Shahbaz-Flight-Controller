#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "messages.hpp"
#include "shahbaz/drivers/vl53l0x/VL53L0X.hpp"
#include "shahbaz/drivers/vl53l0x/VL53L0XWorkItem.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"

namespace {

using shahbaz::drivers::vl53l0x::RangeReading;
using shahbaz::drivers::vl53l0x::Status;
using shahbaz::drivers::vl53l0x::VL53L0X;
using shahbaz::drivers::vl53l0x::VL53L0XWorkItem;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::uorb::TopicStatus;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;
using shahbaz::platform::GpioStatus;
using shahbaz::platform::I2cStatus;

class Vl53Bus final : public shahbaz::platform::I2cBus {
public:
    Vl53Bus() noexcept
    {
        registers[0xC0U] = 0xEEU;
        registers[0xC1U] = 0xAAU;
        registers[0xC2U] = 0x10U;
        registers[0x91U] = 0x5AU;
        registers[0x92U] = 0x85U; // 5 reference SPADs, aperture type.
        registers[0x83U] = 0x01U; // SPAD information ready.
        for (std::size_t i = 0U; i < 6U; ++i) {
            registers[0xB0U + i] = 0xFFU;
        }
        set_range(11U, 850U, 0x0080U, 0x0010U, 5U);
    }

    I2cStatus write(
        const std::uint8_t address,
        const std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t) noexcept override
    {
        const auto status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        if (address != VL53L0X::kDefaultAddress || data == nullptr || length < 2U) {
            return I2cStatus::InvalidArgument;
        }
        const std::uint8_t reg = data[0U];
        ++write_count;
        if (reg == 0xFFU) {
            current_page = data[1U];
        }
        for (std::size_t i = 1U; i < length; ++i) {
            registers[static_cast<std::uint8_t>(reg + i - 1U)] = data[i];
        }
        if (reg == VL53L0X::kSystemInterruptClear) {
            ++interrupt_clear_count;
        }
        return I2cStatus::Ok;
    }

    I2cStatus read(
        const std::uint8_t,
        std::uint8_t*,
        const std::size_t,
        const std::uint32_t) noexcept override
    {
        return I2cStatus::BusError;
    }

    I2cStatus write_read(
        const std::uint8_t address,
        const std::uint8_t* tx_data,
        const std::size_t tx_length,
        std::uint8_t* rx_data,
        const std::size_t rx_length,
        const std::uint32_t) noexcept override
    {
        const auto status = consume_status();
        if (status != I2cStatus::Ok) {
            return status;
        }
        if (address != VL53L0X::kDefaultAddress || tx_data == nullptr ||
            tx_length != 1U || rx_data == nullptr || rx_length == 0U) {
            return I2cStatus::InvalidArgument;
        }

        const std::uint8_t reg = tx_data[0U];
        ++read_count;
        if (reg == 0x83U && rx_length == 1U) {
            // Model the sensor asserting SPAD information ready after the
            // host has armed the hidden-page poll sequence.
            rx_data[0U] = 0x01U;
            return I2cStatus::Ok;
        }
        if (reg == VL53L0X::kResultInterruptStatus && rx_length == 1U) {
            rx_data[0U] = measurement_ready ? 0x07U : 0x00U;
            return I2cStatus::Ok;
        }
        if (reg == VL53L0X::kResultRangeStatus && rx_length == 12U) {
            for (std::size_t i = 0U; i < rx_length; ++i) {
                rx_data[i] = result[i];
            }
            return I2cStatus::Ok;
        }
        if (reg == 0xB0U && rx_length == 6U) {
            for (std::size_t i = 0U; i < 6U; ++i) {
                rx_data[i] = registers[0xB0U + i];
            }
            return I2cStatus::Ok;
        }
        for (std::size_t i = 0U; i < rx_length; ++i) {
            rx_data[i] = registers[static_cast<std::uint8_t>(reg + i)];
        }
        return I2cStatus::Ok;
    }

    void set_next_status(const I2cStatus status) noexcept
    {
        next_status = status;
    }

    void set_range(
        const std::uint8_t device_status,
        const std::uint16_t millimetres,
        const std::uint16_t signal_rate_q9_7,
        const std::uint16_t ambient_rate_q9_7,
        const std::uint16_t spad_count) noexcept
    {
        result.fill(0U);
        result[0U] = static_cast<std::uint8_t>((device_status & 0x0FU) << 3U);
        result[2U] = static_cast<std::uint8_t>(spad_count >> 8U);
        result[3U] = static_cast<std::uint8_t>(spad_count);
        result[6U] = static_cast<std::uint8_t>(signal_rate_q9_7 >> 8U);
        result[7U] = static_cast<std::uint8_t>(signal_rate_q9_7);
        result[8U] = static_cast<std::uint8_t>(ambient_rate_q9_7 >> 8U);
        result[9U] = static_cast<std::uint8_t>(ambient_rate_q9_7);
        result[10U] = static_cast<std::uint8_t>(millimetres >> 8U);
        result[11U] = static_cast<std::uint8_t>(millimetres);
    }

    void reset_chip() noexcept
    {
        registers.fill(0U);
        registers[0xC0U] = 0xEEU;
        registers[0xC1U] = 0xAAU;
        registers[0xC2U] = 0x10U;
        registers[0x91U] = 0x5AU;
        registers[0x92U] = 0x85U;
        registers[0x83U] = 0x01U;
        measurement_ready = true;
    }

    I2cStatus consume_status() noexcept
    {
        const I2cStatus result_status = next_status;
        next_status = I2cStatus::Ok;
        return result_status;
    }

    std::array<std::uint8_t, 256U> registers{};
    std::array<std::uint8_t, 14U> result{};
    std::uint32_t write_count{0U};
    std::uint32_t read_count{0U};
    std::uint32_t interrupt_clear_count{0U};
    std::uint8_t current_page{0U};
    bool measurement_ready{true};
    I2cStatus next_status{I2cStatus::Ok};
};

shahbaz::platform::hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<shahbaz::test::FakeClock*>(context)->now();
}

void advance_and_run(
    shahbaz::test::FakeClock& clock,
    WorkQueue& queue,
    const std::uint64_t delta_us)
{
    clock.advance_us(delta_us);
    EXPECT_TRUE(queue.run_one(clock.now()));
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

void run_until_range_waiting(
    shahbaz::test::FakeClock& clock,
    WorkQueue& queue,
    VL53L0XWorkItem& worker)
{
    for (std::size_t i = 0U; i < 250U &&
         (worker.state() == VL53L0XWorkItem::State::Initializing ||
          worker.state() == VL53L0XWorkItem::State::WaitingForShutdownRelease); ++i) {
        ASSERT_TRUE(run_next_due(clock, queue));
    }
    ASSERT_EQ(worker.state(), VL53L0XWorkItem::State::WaitingForRange);
}

} // namespace

TEST(VL53L0X, IdentifiesTheExpectedModelAndSiliconRevision)
{
    Vl53Bus bus;
    VL53L0X sensor{bus};
    EXPECT_EQ(sensor.initialize_step(), Status::Busy);
    EXPECT_EQ(sensor.address(), 0x29U);
    EXPECT_FALSE(sensor.initialized());

    Vl53Bus wrong_model;
    wrong_model.registers[0xC0U] = 0x00U;
    VL53L0X wrong_sensor{wrong_model};
    EXPECT_EQ(wrong_sensor.initialize_step(), Status::WrongIdentity);

    Vl53Bus unsupported_revision;
    unsupported_revision.registers[0xC2U] = 0x11U;
    VL53L0X unsupported_sensor{unsupported_revision};
    EXPECT_EQ(unsupported_sensor.initialize_step(), Status::UnsupportedRevision);
}

TEST(VL53L0X, MapsDeviceRangeStatusToSTApiRangeStatus)
{
    EXPECT_EQ(VL53L0X::normalize_range_status(11U), 0U);
    EXPECT_EQ(VL53L0X::normalize_range_status(4U), 2U);
    EXPECT_EQ(VL53L0X::normalize_range_status(6U), 4U);
    EXPECT_EQ(VL53L0X::normalize_range_status(9U), 4U);
    EXPECT_EQ(VL53L0X::normalize_range_status(8U), 3U);
    EXPECT_EQ(VL53L0X::normalize_range_status(1U), 5U);
    EXPECT_EQ(VL53L0X::normalize_range_status(0U), 0xFFU);
    EXPECT_EQ(VL53L0X::normalize_range_status(5U), 0xFFU);
}

TEST(VL53L0X, Converts850MillimetresToPoint85MetresAndKeepsRangeStatus)
{
    shahbaz::msg::DistanceSensor output{};
    ASSERT_EQ(
        VL53L0X::make_message(0U, 850U, 30U, 2000U, 90U, 100U, 110U, 20U, output),
        Status::Ok);
    EXPECT_TRUE(output.valid);
    EXPECT_NEAR(output.current_distance_m, 0.85F, 1.0e-6F);
    EXPECT_EQ(output.range_status, 0U);
    EXPECT_EQ(output.signal_quality, 90U);
    EXPECT_EQ(output.timestamp_sample, 100U);
    EXPECT_EQ(output.timestamp, 110U);
}

TEST(VL53L0X, InvalidStatusQualityOutOfRangeAndStaleResultsNeverKeepOldDistance)
{
    shahbaz::msg::DistanceSensor output{};
    ASSERT_EQ(
        VL53L0X::make_message(0U, 850U, 30U, 2000U, 90U, 100U, 110U, 20U, output),
        Status::Ok);

    EXPECT_EQ(
        VL53L0X::make_message(2U, 850U, 30U, 2000U, 90U, 100U, 110U, 20U, output),
        Status::InvalidStatus);
    EXPECT_FALSE(output.valid);
    EXPECT_EQ(output.range_status, 2U);
    EXPECT_TRUE(std::isnan(output.current_distance_m));

    EXPECT_EQ(
        VL53L0X::make_message(0U, 850U, 30U, 2000U, 0U, 100U, 110U, 20U, output),
        Status::InvalidQuality);
    EXPECT_FALSE(output.valid);
    EXPECT_EQ(
        VL53L0X::make_message(0U, 850U, 30U, 2000U, 24U, 100U, 110U, 20U, output),
        Status::InvalidQuality);
    EXPECT_FALSE(output.valid);

    EXPECT_EQ(
        VL53L0X::make_message(0U, 2500U, 30U, 2000U, 90U, 100U, 110U, 20U, output),
        Status::OutOfRange);
    EXPECT_FALSE(output.valid);

    EXPECT_EQ(
        VL53L0X::make_message(0U, 850U, 30U, 2000U, 90U, 100U, 200U, 20U, output),
        Status::Stale);
    EXPECT_FALSE(output.valid);
    EXPECT_TRUE(std::isnan(output.current_distance_m));
}

TEST(VL53L0X, RejectsInvalidRawRangeAndWeakSignalWithoutPublishingValidReading)
{
    Vl53Bus bus;
    VL53L0X sensor{bus};
    for (std::size_t i = 0U; i < 250U && !sensor.initialized(); ++i) {
        const Status status = sensor.initialize_step();
        ASSERT_NE(status, Status::BusError);
        ASSERT_NE(status, Status::WrongIdentity);
        ASSERT_NE(status, Status::UnsupportedRevision);
    }
    ASSERT_TRUE(sensor.initialized());

    RangeReading reading{};
    bus.set_range(11U, VL53L0X::kNoTargetDistanceMm, 0x0080U, 0x0010U, 5U);
    EXPECT_EQ(sensor.read_measurement(reading), Status::OutOfRange);
    EXPECT_FALSE(reading.valid);

    bus.set_range(11U, 850U, 0x0010U, 0x0010U, 5U); // 0.125 MCPS < 0.25 MCPS.
    EXPECT_EQ(sensor.read_measurement(reading), Status::InvalidQuality);
    EXPECT_FALSE(reading.valid);

    bus.set_range(6U, 850U, 0x0080U, 0x0010U, 5U);
    EXPECT_EQ(sensor.read_measurement(reading), Status::InvalidStatus);
    EXPECT_FALSE(reading.valid);
}

TEST(VL53L0X, InitializationAndSingleShotMeasurementRunOnWorkQueueAndPublishToUorb)
{
    Vl53Bus bus;
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    shahbaz::test::HostMutex topic_data_mutex;
    shahbaz::test::HostMutex topic_callback_mutex;
    WorkQueue queue{queue_mutex};
    VL53L0X sensor{bus};
    Topic<shahbaz::msg::DistanceSensor> topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    VL53L0XWorkItem worker{
        queue, sensor, &fake_now, &clock, 30U, 2000U, topic};

    shahbaz::msg::DistanceSensor sample{};
    std::uint64_t generation = 0U;
    EXPECT_EQ(topic.copy(sample, generation), TopicStatus::NotPublished);

    ASSERT_EQ(worker.start(), Status::Ok);
    run_until_range_waiting(clock, queue, worker);
    EXPECT_TRUE(sensor.initialized());
    EXPECT_GT(bus.write_count, 60U);
    EXPECT_EQ(bus.registers[0x88U], 0x00U);
    EXPECT_EQ(bus.registers[0x01U], 0xE8U);
    EXPECT_EQ(bus.registers[0x4FU], 0x00U);
    EXPECT_EQ(bus.registers[0x4EU], 0x2CU);
    EXPECT_EQ(bus.registers[0xB6U], 0xB4U);

    advance_and_run(clock, queue, VL53L0X::kPollIntervalUs);
    ASSERT_EQ(topic.copy(sample, generation), TopicStatus::Ok);
    EXPECT_TRUE(sample.valid);
    EXPECT_EQ(sample.range_status, 0U);
    EXPECT_EQ(sample.signal_quality, 100U);
    EXPECT_NEAR(sample.current_distance_m, 0.85F, 1.0e-6F);
    EXPECT_EQ(worker.successful_samples(), 1U);
    EXPECT_GT(bus.interrupt_clear_count, 0U);

    EXPECT_EQ(worker.stop(), WorkQueueStatus::Ok);
    EXPECT_EQ(worker.state(), VL53L0XWorkItem::State::Stopped);
}

TEST(VL53L0XWorkItem, TimeoutPublishesInvalidMessageAndNeverReusesLastDistance)
{
    Vl53Bus bus;
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    shahbaz::test::HostMutex topic_data_mutex;
    shahbaz::test::HostMutex topic_callback_mutex;
    WorkQueue queue{queue_mutex};
    VL53L0X sensor{bus};
    Topic<shahbaz::msg::DistanceSensor> topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    VL53L0XWorkItem worker{
        queue, sensor, &fake_now, &clock, 30U, 2000U, topic,
        VL53L0XWorkItem::kDefaultMaxSampleAgeUs, 5000U};

    ASSERT_EQ(worker.start(), Status::Ok);
    run_until_range_waiting(clock, queue, worker);
    bus.measurement_ready = false;
    for (std::size_t i = 0U; i < 8U && worker.state() == VL53L0XWorkItem::State::WaitingForRange; ++i) {
        advance_and_run(clock, queue, VL53L0X::kPollIntervalUs);
    }

    shahbaz::msg::DistanceSensor sample{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(topic.copy(sample, generation), TopicStatus::Ok);
    EXPECT_FALSE(sample.valid);
    EXPECT_EQ(sample.range_status, 0xFFU);
    EXPECT_TRUE(std::isnan(sample.current_distance_m));
    EXPECT_EQ(worker.state(), VL53L0XWorkItem::State::Fault);
}


TEST(VL53L0XWorkItem, WeakSignalReplacesPreviousValidRangeWithInvalidSample)
{
    Vl53Bus bus;
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex queue_mutex;
    shahbaz::test::HostMutex topic_data_mutex;
    shahbaz::test::HostMutex topic_callback_mutex;
    WorkQueue queue{queue_mutex};
    VL53L0X sensor{bus};
    Topic<shahbaz::msg::DistanceSensor> topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    VL53L0XWorkItem worker{queue, sensor, &fake_now, &clock, 30U, 2000U, topic};

    ASSERT_EQ(worker.start(), Status::Ok);
    run_until_range_waiting(clock, queue, worker);
    advance_and_run(clock, queue, VL53L0X::kPollIntervalUs);

    shahbaz::msg::DistanceSensor sample{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(topic.copy(sample, generation), TopicStatus::Ok);
    ASSERT_TRUE(sample.valid);
    ASSERT_EQ(worker.successful_samples(), 1U);

    bus.set_range(11U, 850U, 0x0010U, 0x0010U, 5U); // Below 0.25 MCPS.
    advance_and_run(clock, queue, VL53L0XWorkItem::kMeasurementPeriodUs);
    ASSERT_EQ(worker.state(), VL53L0XWorkItem::State::WaitingForRange);
    advance_and_run(clock, queue, VL53L0X::kPollIntervalUs);

    ASSERT_EQ(topic.copy(sample, generation), TopicStatus::Ok);
    EXPECT_FALSE(sample.valid);
    EXPECT_EQ(sample.range_status, 0U);
    EXPECT_LT(sample.signal_quality, VL53L0X::kMinimumValidQuality);
    EXPECT_TRUE(std::isnan(sample.current_distance_m));
    EXPECT_EQ(worker.successful_samples(), 1U);
    EXPECT_EQ(worker.state(), VL53L0XWorkItem::State::WaitingForNextMeasurement);
}

TEST(VL53L0XWorkItem, NackFailsClosedAndCanRecoverAfterExplicitXshutReset)
{
    Vl53Bus bus;
    shahbaz::test::FakeClock clock;
    shahbaz::test::HostMutex mutex;
    WorkQueue queue{mutex};
    shahbaz::test::FakeGpio gpio;
    VL53L0X sensor{bus, &gpio};
    std::uint32_t callback_count = 0U;
    bool last_valid = false;
    const auto callback = [](void* context, const shahbaz::msg::DistanceSensor& sample) noexcept {
        auto* const state = static_cast<std::pair<std::uint32_t*, bool*>*>(context);
        ++(*state->first);
        *state->second = sample.valid;
    };
    std::pair<std::uint32_t*, bool*> capture{&callback_count, &last_valid};
    VL53L0XWorkItem worker{
        queue, sensor, &fake_now, &clock, 30U, 2000U,
        VL53L0XWorkItem::kDefaultMaxSampleAgeUs,
        VL53L0XWorkItem::kDefaultRangeTimeoutUs,
        callback, &capture};

    ASSERT_EQ(worker.start(), Status::Ok);
    bool shutdown_level = true;
    ASSERT_EQ(gpio.read(13U, shutdown_level), GpioStatus::Ok);
    EXPECT_FALSE(shutdown_level);

    run_until_range_waiting(clock, queue, worker);
    bus.set_next_status(I2cStatus::Nack);
    advance_and_run(clock, queue, VL53L0X::kPollIntervalUs);
    EXPECT_EQ(worker.state(), VL53L0XWorkItem::State::Fault);
    EXPECT_GT(callback_count, 0U);
    EXPECT_FALSE(last_valid);

    EXPECT_EQ(worker.stop(), WorkQueueStatus::Ok);
    bus.reset_chip(); // Mock the hardware reset caused by the XSHUT low pulse.
    ASSERT_EQ(worker.start(), Status::Ok);
    run_until_range_waiting(clock, queue, worker);
    advance_and_run(clock, queue, VL53L0X::kPollIntervalUs);
    EXPECT_TRUE(last_valid);
    EXPECT_EQ(worker.successful_samples(), 1U);
}

TEST(VL53L0X, XshutIsOptionalAndNotTouchedWithoutExplicitGpioBackend)
{
    shahbaz::test::FakeGpio gpio;
    bool level = false;
    EXPECT_EQ(gpio.read(13U, level), GpioStatus::InvalidState);

    Vl53Bus bus;
    VL53L0X sensor{bus};
    EXPECT_FALSE(sensor.has_xshut());
    EXPECT_EQ(sensor.set_shutdown(false), Status::GpioError);
    EXPECT_EQ(gpio.read(13U, level), GpioStatus::InvalidState);
}
