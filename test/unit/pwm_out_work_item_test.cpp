/**
 * @file pwm_out_work_item_test.cpp
 * @brief Host tests for the 1 kHz stale-safe PWM topic consumer.
 */
#include <array>
#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

#include "FlightTopics.hpp"
#include "PwmOutWorkItem.hpp"
#include "fake_platform.hpp"
#include "shahbaz/drivers/pwm_out/PwmOut.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"

namespace {
using namespace shahbaz;
using app::FlightTopics;
using app::PwmOutWorkItem;
using app::PwmOutWorkItemStatus;
using drivers::pwm_out::Config;
using drivers::pwm_out::PwmOut;
using drivers::pwm_out::Status;
using middleware::work_queue::WorkQueue;
using middleware::work_queue::WorkQueueStatus;
using platform::PwmStatus;
using test::FakeClock;
using test::HostMutex;

platform::hrt_abstime clock_now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

class FakePwmTimer final : public platform::PwmTimer {
public:
    PwmStatus configure_channel(
        const std::uint8_t channel, const std::uint32_t frequency_hz,
        const std::uint16_t min_pulse_us,
        const std::uint16_t max_pulse_us) noexcept override
    {
        if (channel >= configured.size()) {
            return PwmStatus::InvalidChannel;
        }
        if (fail_configure_channel == channel) {
            return PwmStatus::HardwareError;
        }
        configured[channel] = true;
        frequency[channel] = frequency_hz;
        minimum[channel] = min_pulse_us;
        maximum[channel] = max_pulse_us;
        return PwmStatus::Ok;
    }

    PwmStatus set_pulse_width(
        const std::uint8_t channel, const std::uint16_t pulse_us) noexcept override
    {
        if (channel >= pulse.size()) {
            return PwmStatus::InvalidChannel;
        }
        if (fail_write_channel == channel) {
            return PwmStatus::HardwareError;
        }
        if (!configured[channel]) {
            return PwmStatus::NotInitialized;
        }
        pulse[channel] = pulse_us;
        return PwmStatus::Ok;
    }

    PwmStatus disable_channel(const std::uint8_t channel) noexcept override
    {
        if (channel >= disabled.size()) {
            return PwmStatus::InvalidChannel;
        }
        if (fail_disable_channel == channel) {
            return PwmStatus::HardwareError;
        }
        configured[channel] = false;
        disabled[channel] = true;
        return PwmStatus::Ok;
    }

    std::array<bool, 16U> configured{};
    std::array<bool, 16U> disabled{};
    std::array<std::uint32_t, 16U> frequency{};
    std::array<std::uint16_t, 16U> minimum{};
    std::array<std::uint16_t, 16U> maximum{};
    std::array<std::uint16_t, 16U> pulse{};
    std::uint8_t fail_configure_channel{0xFFU};
    std::uint8_t fail_write_channel{0xFFU};
    std::uint8_t fail_disable_channel{0xFFU};
};

struct Fixture final {
    Fixture() noexcept
        : queue(queue_mutex),
          topics(topic_mutex, callback_mutex),
          output(timer, topics.actuator_output_status, {}),
          work_item(queue, output, topics, state_mutex, &clock_now, &clock)
    {
    }

    [[nodiscard]] bool initialize_output() noexcept
    {
        const Config config{400U, 900U, 1100U, 2000U, 900U, 20000U, 50000U};
        return output.configure(config) == Status::Ok &&
               output.init() == Status::Ok;
    }

    [[nodiscard]] msg::ActuatorArmed armed_state(
        const bool armed, const std::uint64_t timestamp) const noexcept
    {
        msg::ActuatorArmed value{};
        value.timestamp = timestamp;
        value.timestamp_sample = timestamp;
        value.armed = armed;
        value.valid = true;
        return value;
    }

    [[nodiscard]] msg::ActuatorMotors motors(
        const std::uint64_t timestamp, const float control = 0.5F) const noexcept
    {
        msg::ActuatorMotors value{};
        value.timestamp = timestamp;
        value.timestamp_sample = timestamp;
        value.valid = true;
        value.valid_mask = 0x0FU;
        value.sequence = 1U;
        for (float& motor_control : value.control) {
            motor_control = control;
        }
        return value;
    }

    FakeClock clock;
    HostMutex queue_mutex;
    HostMutex topic_mutex;
    HostMutex callback_mutex;
    HostMutex state_mutex;
    WorkQueue queue;
    FlightTopics topics;
    FakePwmTimer timer;
    PwmOut output;
    PwmOutWorkItem work_item;
};

TEST(PwmOutWorkItem, RequiresAnExplicitlyInitializedOutput)
{
    Fixture f;
    EXPECT_EQ(f.work_item.start(20000U), PwmOutWorkItemStatus::InvalidState);
    EXPECT_FALSE(f.work_item.active());
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_FALSE(f.timer.configured[gpio]);
    }
}

TEST(PwmOutWorkItem, AppliesFreshArmedMotorFramesAndDisarmsImmediately)
{
    Fixture f;
    f.clock.advance_us(100000U);
    ASSERT_TRUE(f.initialize_output());
    ASSERT_EQ(f.work_item.start(20000U), PwmOutWorkItemStatus::Ok);

    ASSERT_NE(f.topics.actuator_armed.publish(
        f.armed_state(true, f.clock.now())), 0U);
    ASSERT_NE(f.topics.actuator_motors.publish(
        f.motors(f.clock.now())), 0U);

    f.clock.advance_us(PwmOutWorkItem::kRunIntervalUs);
    ASSERT_TRUE(f.queue.run_one(f.clock.now()));
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_EQ(f.timer.pulse[gpio], 1550U);
    }

    const std::uint64_t disarm_time = f.clock.now();
    ASSERT_NE(f.topics.actuator_armed.publish(
        f.armed_state(false, disarm_time)), 0U);
    f.clock.advance_us(PwmOutWorkItem::kRunIntervalUs);
    ASSERT_TRUE(f.queue.run_one(f.clock.now()));
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_EQ(f.timer.pulse[gpio], 900U);
    }

    EXPECT_EQ(f.work_item.stop(), PwmOutWorkItemStatus::Ok);
    EXPECT_FALSE(f.work_item.active());
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_TRUE(f.timer.disabled[gpio]);
        EXPECT_EQ(f.timer.pulse[gpio], 900U);
    }
}

TEST(PwmOutWorkItem, MissingOrStaleArmStateForcesDisarmedOutput)
{
    Fixture f;
    f.clock.advance_us(100000U);
    ASSERT_TRUE(f.initialize_output());
    ASSERT_EQ(f.work_item.start(500U), PwmOutWorkItemStatus::Ok);

    ASSERT_NE(f.topics.actuator_armed.publish(
        f.armed_state(true, f.clock.now())), 0U);
    ASSERT_NE(f.topics.actuator_motors.publish(
        f.motors(f.clock.now(), 0.9F)), 0U);

    f.clock.advance_us(PwmOutWorkItem::kRunIntervalUs);
    ASSERT_TRUE(f.queue.run_one(f.clock.now()));
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_EQ(f.timer.pulse[gpio], 900U);
    }
    EXPECT_EQ(f.work_item.stop(), PwmOutWorkItemStatus::Ok);
}

TEST(PwmOutWorkItem, StoppedPublisherIsPolledAndOutputIsShutDown)
{
    Fixture f;
    f.clock.advance_us(100000U);
    ASSERT_TRUE(f.initialize_output());
    ASSERT_EQ(f.work_item.start(20000U), PwmOutWorkItemStatus::Ok);

    f.clock.advance_us(PwmOutWorkItem::kRunIntervalUs);
    ASSERT_TRUE(f.queue.run_one(f.clock.now()));
    EXPECT_EQ(f.output.last_pulses()[0U], 900U);

    EXPECT_EQ(f.work_item.stop(), PwmOutWorkItemStatus::Ok);
    EXPECT_EQ(f.work_item.stop(), PwmOutWorkItemStatus::Ok);
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_TRUE(f.timer.disabled[gpio]);
    }
}

TEST(PwmOutWorkItem, DisableFailureRemainsObservableAndCanBeRetried)
{
    Fixture f;
    f.clock.advance_us(100000U);
    ASSERT_TRUE(f.initialize_output());
    ASSERT_EQ(f.work_item.start(20000U), PwmOutWorkItemStatus::Ok);
    f.timer.fail_disable_channel = 5U;

    EXPECT_EQ(f.work_item.stop(), PwmOutWorkItemStatus::OutputFailure);
    EXPECT_FALSE(f.timer.disabled[5U]);

    f.timer.fail_disable_channel = 0xFFU;
    EXPECT_EQ(f.work_item.stop(), PwmOutWorkItemStatus::Ok);
    EXPECT_TRUE(f.timer.disabled[5U]);
}

} // namespace
