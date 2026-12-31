#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "messages.hpp"
#include "shahbaz/drivers/pwm_out/PwmOut.hpp"
#include "shahbaz/control_allocation/Allocator.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"

namespace {

using shahbaz::drivers::pwm_out::Config;
using shahbaz::drivers::pwm_out::PwmOut;
using shahbaz::drivers::pwm_out::Status;
using shahbaz::control_allocation::QuadAllocator;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::uorb::TopicStatus;
using shahbaz::platform::PwmStatus;

class FakePwm final : public shahbaz::platform::PwmTimer {
public:
    PwmStatus configure_channel(
        const std::uint8_t channel,
        const std::uint32_t frequency,
        const std::uint16_t min_pulse,
        const std::uint16_t max_pulse) noexcept override
    {
        if (configure_failure) return PwmStatus::HardwareError;
        if (channel >= configured.size()) return PwmStatus::InvalidChannel;
        configured[channel] = true;
        frequency_hz[channel] = frequency;
        min_us[channel] = min_pulse;
        max_us[channel] = max_pulse;
        configured_order[configured_count++] = channel;
        return PwmStatus::Ok;
    }

    PwmStatus set_pulse_width(
        const std::uint8_t channel,
        const std::uint16_t pulse) noexcept override
    {
        ++write_count;
        if (channel >= last_pulse.size()) return PwmStatus::InvalidChannel;
        if (channel == fail_channel) return PwmStatus::HardwareError;
        last_pulse[channel] = pulse;
        return PwmStatus::Ok;
    }

    PwmStatus disable_channel(const std::uint8_t channel) noexcept override
    {
        if (channel >= disabled.size()) return PwmStatus::InvalidChannel;
        if (channel == fail_disable_channel) return PwmStatus::HardwareError;
        disabled[channel] = true;
        configured[channel] = false;
        return PwmStatus::Ok;
    }

    std::array<bool, 16U> configured{};
    std::array<bool, 16U> disabled{};
    std::array<std::uint32_t, 16U> frequency_hz{};
    std::array<std::uint16_t, 16U> min_us{};
    std::array<std::uint16_t, 16U> max_us{};
    std::array<std::uint16_t, 16U> last_pulse{};
    std::array<std::uint8_t, 4U> configured_order{};
    std::size_t configured_count{0U};
    std::size_t write_count{0U};
    std::uint8_t fail_channel{0xFFU};
    std::uint8_t fail_disable_channel{0xFFU};
    bool configure_failure{false};
};

struct Fixture final {
    explicit Fixture(const Config& initial = Config{400U, 900U, 1100U, 2000U, 900U, 20U, 50U}) noexcept
        : config(initial), output(pwm, fault_topic, config) {}
    shahbaz::test::HostMutex topic_data_mutex;
    shahbaz::test::HostMutex topic_callback_mutex;
    Topic<shahbaz::msg::ActuatorOutputStatus> fault_topic{
        shahbaz::msg::TopicId::ActuatorOutputStatus,
        topic_data_mutex,
        topic_callback_mutex};
    FakePwm pwm;
    Config config;
    PwmOut output;

    shahbaz::msg::ActuatorMotors valid_motors(
        const std::uint64_t sample_time = 100U) const noexcept
    {
        shahbaz::msg::ActuatorMotors motors{};
        motors.valid = true;
        motors.valid_mask = 0x0FU;
        motors.timestamp_sample = sample_time;
        motors.sequence = 7U;
        for (float& value : motors.control) value = 0.5F;
        return motors;
    }

    shahbaz::msg::ActuatorArmed armed_state() const noexcept
    {
        shahbaz::msg::ActuatorArmed armed{};
        armed.valid = true;
        armed.armed = true;
        return armed;
    }

    shahbaz::msg::ActuatorOutputStatus latest_fault() const noexcept
    {
        shahbaz::msg::ActuatorOutputStatus event{};
        std::uint64_t generation = 0U;
        (void)fault_topic.copy(event, generation);
        return event;
    }
};

} // namespace

TEST(PwmOut, QuadXAllocatorSignsReachFourPwmChannelsAndDisarmImmediately)
{
    struct Scenario final {
        float roll;
        float pitch;
        float yaw;
        std::array<int, 4U> expected_sign;
    };
    constexpr std::array<Scenario, 6U> scenarios{{
        { 0.1F,  0.0F,  0.0F, {{ 1, -1,  1, -1}}}, // roll+
        {-0.1F,  0.0F,  0.0F, {{-1,  1, -1,  1}}}, // roll-
        { 0.0F,  0.1F,  0.0F, {{-1, -1,  1,  1}}}, // pitch+
        { 0.0F, -0.1F,  0.0F, {{ 1,  1, -1, -1}}}, // pitch-
        { 0.0F,  0.0F,  0.1F, {{ 1, -1, -1,  1}}}, // yaw+
        { 0.0F,  0.0F, -0.1F, {{-1,  1,  1, -1}}}  // yaw-
    }};

    QuadAllocator allocator;
    Fixture fixture;
    ASSERT_EQ(fixture.output.init(), Status::Ok);
    auto armed = fixture.armed_state();

    for (const Scenario& scenario : scenarios) {
        const auto allocation = allocator.allocate({
            scenario.roll, scenario.pitch, scenario.yaw, 0.5F});
        ASSERT_TRUE(allocation.valid);

        auto motors = fixture.valid_motors(100U);
        for (std::size_t motor = 0U; motor < PwmOut::kGpio.size(); ++motor) {
            motors.control[motor] = allocation.motor[motor];
        }
        ASSERT_EQ(fixture.output.update(motors, armed, 101U), Status::Ok);

        for (std::size_t motor = 0U; motor < PwmOut::kGpio.size(); ++motor) {
            const std::uint8_t gpio = PwmOut::kGpio[motor];
            if (scenario.expected_sign[motor] > 0) {
                EXPECT_GT(fixture.pwm.last_pulse[gpio], 1550U);
            } else {
                EXPECT_LT(fixture.pwm.last_pulse[gpio], 1550U);
            }
        }
    }

    // Disarm must synchronously drive every configured channel to its
    // explicitly configured safe pulse (the mock's test value is 900 us).
    armed.armed = false;
    const auto last_command = fixture.valid_motors(100U);
    EXPECT_EQ(fixture.output.update(last_command, armed, 102U), Status::Disarmed);
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_EQ(fixture.pwm.last_pulse[gpio], 900U);
    }
}

TEST(PwmOut, MapsFourMotorsToWiringGpioAndUsesExplicitConfiguration)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    EXPECT_EQ(f.pwm.configured_count, 4U);
    EXPECT_EQ(f.pwm.configured_order[0U], 4U);
    EXPECT_EQ(f.pwm.configured_order[1U], 5U);
    EXPECT_EQ(f.pwm.configured_order[2U], 6U);
    EXPECT_EQ(f.pwm.configured_order[3U], 7U);
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_EQ(f.pwm.frequency_hz[gpio], 400U);
        EXPECT_EQ(f.pwm.min_us[gpio], 900U);
        EXPECT_EQ(f.pwm.max_us[gpio], 2000U);
        EXPECT_EQ(f.pwm.last_pulse[gpio], 900U);
    }

    const auto motors = f.valid_motors();
    EXPECT_EQ(f.output.update(motors, f.armed_state(), 101U), Status::Ok);
    for (const std::uint8_t gpio : PwmOut::kGpio) {
        EXPECT_EQ(f.pwm.last_pulse[gpio], 1550U);
    }
}

TEST(PwmOut, RejectsUnconfiguredOrInvalidPulseAndFrequencyValues)
{
    Fixture f{Config{0U, 900U, 1100U, 2000U, 900U, 20U, 50U}};
    EXPECT_EQ(f.output.init(), Status::InvalidConfig);

    Fixture invalid_order{Config{400U, 1200U, 1100U, 2000U, 900U, 20U, 50U}};
    EXPECT_EQ(invalid_order.output.init(), Status::InvalidConfig);

    Fixture no_policy{Config{400U, 900U, 1100U, 2000U, 900U, 20U, 0U}};
    EXPECT_EQ(no_policy.output.init(), Status::InvalidConfig);
}

TEST(PwmOut, DisarmedAndAllLockdownStatesWriteOnlyConfiguredDisarmedPulse)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    auto armed = f.armed_state();
    auto motors = f.valid_motors();
    ASSERT_EQ(f.output.update(motors, armed, 101U), Status::Ok);

    armed.armed = false;
    EXPECT_EQ(f.output.update(motors, armed, 102U), Status::Disarmed);
    for (const std::uint8_t gpio : PwmOut::kGpio) EXPECT_EQ(f.pwm.last_pulse[gpio], 900U);

    armed.armed = true;
    armed.lockdown = true;
    EXPECT_EQ(f.output.update(motors, armed, 103U), Status::Lockdown);
    armed.lockdown = false;
    armed.force_failsafe = true;
    EXPECT_EQ(f.output.update(motors, armed, 104U), Status::Lockdown);
    armed.force_failsafe = false;
    armed.manual_lockdown = true;
    EXPECT_EQ(f.output.update(motors, armed, 105U), Status::Lockdown);
}

TEST(PwmOut, StaleCommandIsPublishedAndLastOutputIsHeldOnlyForConfiguredBound)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    const auto armed = f.armed_state();
    auto motors = f.valid_motors(100U);
    ASSERT_EQ(f.output.update(motors, armed, 101U), Status::Ok);
    const std::size_t writes_before_stale = f.pwm.write_count;

    EXPECT_EQ(f.output.update(motors, armed, 121U), Status::Stale);
    EXPECT_TRUE(f.output.fault_active());
    EXPECT_EQ(f.pwm.write_count, writes_before_stale);
    for (const std::uint8_t gpio : PwmOut::kGpio) EXPECT_EQ(f.pwm.last_pulse[gpio], 1550U);

    const auto event = f.latest_fault();
    EXPECT_TRUE(event.valid);
    EXPECT_EQ(event.fault, shahbaz::msg::ActuatorOutputFault::StaleCommand);
    EXPECT_EQ(event.channel, PwmOut::kAllChannels);
    EXPECT_EQ(event.error_count, 1U);

    EXPECT_EQ(f.output.update(motors, armed, 151U), Status::Stale);
    for (const std::uint8_t gpio : PwmOut::kGpio) EXPECT_EQ(f.pwm.last_pulse[gpio], 1550U);

    EXPECT_EQ(f.output.update(motors, armed, 172U), Status::Stale);
    for (const std::uint8_t gpio : PwmOut::kGpio) EXPECT_EQ(f.pwm.last_pulse[gpio], 900U);
}

TEST(PwmOut, RejectsNanInfAndIncompleteMasksWithoutUsingInvalidValues)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    const auto armed = f.armed_state();
    auto motors = f.valid_motors();
    motors.control[1U] = NAN;
    EXPECT_EQ(f.output.update(motors, armed, 101U), Status::InvalidCommand);
    EXPECT_EQ(f.latest_fault().fault, shahbaz::msg::ActuatorOutputFault::InvalidCommand);
    EXPECT_EQ(f.pwm.last_pulse[4U], 900U);

    motors.control[1U] = INFINITY;
    EXPECT_EQ(f.output.update(motors, armed, 102U), Status::InvalidCommand);
    motors.control[1U] = 0.5F;
    motors.valid_mask = 0x07U;
    EXPECT_EQ(f.output.update(motors, armed, 103U), Status::InvalidCommand);
    EXPECT_EQ(f.output.error_count(), 1U);
}

TEST(PwmOut, FutureTimestampIsRejectedAsStale)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    const auto motors = f.valid_motors(200U);
    EXPECT_EQ(f.output.update(motors, f.armed_state(), 199U), Status::Stale);
    EXPECT_EQ(f.latest_fault().fault, shahbaz::msg::ActuatorOutputFault::StaleCommand);
}

TEST(PwmOut, ValidCommandRecoversAndPublishesFaultClear)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    const auto armed = f.armed_state();
    auto motors = f.valid_motors(100U);
    EXPECT_EQ(f.output.update(motors, armed, 121U), Status::Stale);
    EXPECT_TRUE(f.output.fault_active());

    motors.timestamp_sample = 130U;
    EXPECT_EQ(f.output.update(motors, armed, 131U), Status::Ok);
    EXPECT_FALSE(f.output.fault_active());
    EXPECT_EQ(f.latest_fault().fault, shahbaz::msg::ActuatorOutputFault::None);
}

TEST(PwmOut, HardwareFailureIsObservableAndAttemptsSafeOutputOnEveryChannel)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    f.pwm.fail_channel = 5U;
    const auto motors = f.valid_motors();
    EXPECT_EQ(f.output.update(motors, f.armed_state(), 101U), Status::HardwareError);
    EXPECT_EQ(f.latest_fault().fault, shahbaz::msg::ActuatorOutputFault::HardwareFailure);
    EXPECT_EQ(f.latest_fault().channel, 1U);
    EXPECT_EQ(f.pwm.last_pulse[4U], 900U);
    EXPECT_EQ(f.pwm.last_pulse[6U], 900U);
    EXPECT_EQ(f.pwm.last_pulse[7U], 900U);
}

TEST(PwmOut, PollDetectsStoppedPublisherAndExpiresLastOutputWithoutNewUpdate)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    const auto armed = f.armed_state();
    const auto motors = f.valid_motors(100U);
    ASSERT_EQ(f.output.update(motors, armed, 101U), Status::Ok);

    EXPECT_EQ(f.output.poll(120U, armed), Status::Ok);
    EXPECT_EQ(f.output.poll(121U, armed), Status::Stale);
    EXPECT_EQ(f.latest_fault().fault, shahbaz::msg::ActuatorOutputFault::StaleCommand);
    EXPECT_EQ(f.pwm.last_pulse[4U], 1550U);

    EXPECT_EQ(f.output.poll(170U, armed), Status::Stale);
    EXPECT_EQ(f.pwm.last_pulse[4U], 1550U);
    EXPECT_EQ(f.output.poll(171U, armed), Status::Stale);
    for (const std::uint8_t gpio : PwmOut::kGpio) EXPECT_EQ(f.pwm.last_pulse[gpio], 900U);
}

TEST(PwmOut, PollRequiresAValidCommandBeforeArmedOutput)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    const auto armed = f.armed_state();
    EXPECT_EQ(f.output.poll(10U, armed), Status::InvalidCommand);
    EXPECT_EQ(f.latest_fault().fault, shahbaz::msg::ActuatorOutputFault::InvalidCommand);
    EXPECT_EQ(f.output.poll(61U, armed), Status::Stale);
    for (const std::uint8_t gpio : PwmOut::kGpio) EXPECT_EQ(f.pwm.last_pulse[gpio], 900U);
}

TEST(PwmOut, ShutdownDisablesEveryChannelAndRetriesFailedChannel)
{
    Fixture f;
    ASSERT_EQ(f.output.init(), Status::Ok);
    f.pwm.fail_disable_channel = 5U;
    EXPECT_EQ(f.output.shutdown(100U), Status::HardwareError);
    EXPECT_TRUE(f.pwm.disabled[4U]);
    EXPECT_FALSE(f.pwm.disabled[5U]);
    EXPECT_TRUE(f.pwm.disabled[6U]);
    EXPECT_TRUE(f.pwm.disabled[7U]);

    f.pwm.fail_disable_channel = 0xFFU;
    EXPECT_EQ(f.output.shutdown(200U), Status::Ok);
    EXPECT_TRUE(f.pwm.disabled[5U]);
}

TEST(PwmOut, ConfigureFailureDisablesAllChannelsAndDoesNotInitialize)
{
    Fixture f;
    f.pwm.configure_failure = true;
    EXPECT_EQ(f.output.init(), Status::HardwareError);
    EXPECT_FALSE(f.output.initialized());
    for (const std::uint8_t gpio : PwmOut::kGpio) EXPECT_TRUE(f.pwm.disabled[gpio]);
}

