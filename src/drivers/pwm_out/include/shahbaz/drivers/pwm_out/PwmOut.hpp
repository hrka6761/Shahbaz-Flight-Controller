/**
 * @file PwmOut.hpp
 * @brief Four-channel ESC PWM output gate with bounded stale-command handling.
 */
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/platform/pwm_timer.hpp"

namespace shahbaz::drivers::pwm_out {

enum class Status : std::uint8_t {
    Ok,
    InvalidConfig,
    NotInitialized,
    Disarmed,
    Lockdown,
    InvalidCommand,
    Stale,
    HardwareError
};

/**
 * @brief ESC values are deliberately explicit; no pulse or frequency is calibrated here.
 *
 * failsafe_hold_us is a bounded last-output hold selected by system safety analysis.
 * A value of zero is rejected so callers must deliberately choose a policy interval.
 */
struct Config final {
    std::uint32_t frequency_hz{0U};
    std::uint16_t min_us{0U};
    std::uint16_t idle_us{0U};
    std::uint16_t max_us{0U};
    std::uint16_t disarmed_us{0U};
    std::uint64_t max_age_us{0U};
    std::uint64_t failsafe_hold_us{0U};
};

class PwmOut final {
public:
    static constexpr std::array<std::uint8_t, 4U> kGpio{{4U, 5U, 6U, 7U}};
    static constexpr std::uint8_t kAllChannels = 0xFFU;

    using FaultTopic = middleware::uorb::Topic<msg::ActuatorOutputStatus>;

    PwmOut(
        platform::PwmTimer& pwm,
        FaultTopic& fault_topic,
        const Config& config) noexcept
        : pwm_(pwm), fault_topic_(fault_topic), config_(config)
    {
    }

    PwmOut(const PwmOut&) = delete;
    PwmOut& operator=(const PwmOut&) = delete;

    [[nodiscard]] Status init() noexcept
    {
        if (config_.frequency_hz == 0U ||
            config_.min_us == 0U ||
            config_.min_us > config_.idle_us ||
            config_.idle_us > config_.max_us ||
            config_.disarmed_us < config_.min_us ||
            config_.disarmed_us > config_.max_us ||
            config_.max_age_us == 0U ||
            config_.failsafe_hold_us == 0U) {
            return Status::InvalidConfig;
        }

        for (const std::uint8_t gpio : kGpio) {
            if (pwm_.configure_channel(
                    gpio, config_.frequency_hz, config_.min_us, config_.max_us) !=
                platform::PwmStatus::Ok) {
                disable_all();
                return Status::HardwareError;
            }
        }

        if (write_all(config_.disarmed_us) != Status::Ok) {
            disable_all();
            publish_fault(msg::ActuatorOutputFault::HardwareFailure, kAllChannels, now);
            return Status::HardwareError;
        }

        last_pulses_.fill(config_.disarmed_us);
        initialized_ = true;
        return Status::Ok;
    }

    /**
     * @brief Apply one validated actuator frame.
     *
     * Explicit Disarmed/lockdown states request the configured disarmed pulse.
     * An Armed invalid/stale frame is reported to Commander and does not silently
     * become a disarm command: the last output is bounded by failsafe_hold_us.
     */
    [[nodiscard]] Status update(
        const msg::ActuatorMotors& motors,
        const msg::ActuatorArmed& armed,
        const std::uint64_t now) noexcept
    {
        if (!initialized_) {
            return Status::NotInitialized;
        }

        if (!armed.valid || !armed.armed) {
            clear_fault_latch(now);
            return write_safe_state(Status::Disarmed, now);
        }
        if (armed.lockdown || armed.force_failsafe || armed.manual_lockdown) {
            clear_fault_latch(now);
            return write_safe_state(Status::Lockdown, now);
        }

        const Status validation = validate(motors, now);
        if (validation != Status::Ok) {
            const msg::ActuatorOutputFault fault =
                validation == Status::Stale
                    ? msg::ActuatorOutputFault::StaleCommand
                    : msg::ActuatorOutputFault::InvalidCommand;
            handle_armed_fault(fault, now);
            return validation;
        }

        std::array<std::uint16_t, 4U> pulses{};
        for (std::size_t i = 0U; i < pulses.size(); ++i) {
            const float span = static_cast<float>(config_.max_us - config_.idle_us);
            const float pulse = static_cast<float>(config_.idle_us) +
                motors.control[i] * span;
            pulses[i] = static_cast<std::uint16_t>(pulse);
        }

        for (std::size_t i = 0U; i < pulses.size(); ++i) {
            if (pwm_.set_pulse_width(kGpio[i], pulses[i]) != platform::PwmStatus::Ok) {
                (void)write_all(config_.disarmed_us);
                publish_fault(
                    msg::ActuatorOutputFault::HardwareFailure,
                    static_cast<std::uint8_t>(i),
                    now);
                fault_active_ = true;
                fault_started_at_ = now;
                return Status::HardwareError;
            }
        }

        last_pulses_ = pulses;
        last_command_sample_ = motors.timestamp_sample;
        has_valid_command_ = true;
        clear_fault_latch(now);
        return Status::Ok;
    }

    /**
     * @brief Periodic watchdog called even when no new actuator message arrives.
     *
     * The output integration must call poll at a bounded cadence. It detects a
     * stopped publisher and expires the last accepted command independently of update().
     */
    [[nodiscard]] Status poll(
        const std::uint64_t now,
        const msg::ActuatorArmed& armed) noexcept
    {
        if (!initialized_) return Status::NotInitialized;
        if (!armed.valid || !armed.armed) {
            has_valid_command_ = false;
            clear_fault_latch(now);
            return write_safe_state(Status::Disarmed, now);
        }
        if (armed.lockdown || armed.force_failsafe || armed.manual_lockdown) {
            has_valid_command_ = false;
            clear_fault_latch(now);
            return write_safe_state(Status::Lockdown, now);
        }

        if (fault_active_) {
            if (now < fault_started_at_ ||
                now - fault_started_at_ > config_.failsafe_hold_us) {
                return write_safe_state(Status::Stale, now);
            }
            return Status::Stale;
        }

        if (!has_valid_command_) {
            handle_armed_fault(msg::ActuatorOutputFault::InvalidCommand, now);
            return Status::InvalidCommand;
        }

        if (now < last_command_sample_ ||
            now - last_command_sample_ > config_.max_age_us) {
            const std::uint64_t deadline = now < last_command_sample_
                ? now
                : (last_command_sample_ > (std::numeric_limits<std::uint64_t>::max() - config_.max_age_us)
                    ? std::numeric_limits<std::uint64_t>::max()
                    : last_command_sample_ + config_.max_age_us);
            if (!fault_active_) {
                fault_active_ = true;
                fault_started_at_ = deadline;
                publish_fault(msg::ActuatorOutputFault::StaleCommand, kAllChannels, now);
            }
            if (now < fault_started_at_ ||
                now - fault_started_at_ > config_.failsafe_hold_us) {
                return write_safe_state(Status::Stale, now);
            }
            return Status::Stale;
        }
        return Status::Ok;
    }

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] std::uint32_t error_count() const noexcept { return error_count_; }
    [[nodiscard]] bool fault_active() const noexcept { return fault_active_; }
    [[nodiscard]] const std::array<std::uint16_t, 4U>& last_pulses() const noexcept
    {
        return last_pulses_;
    }

private:
    [[nodiscard]] Status validate(
        const msg::ActuatorMotors& motors,
        const std::uint64_t now) const noexcept
    {
        if (!motors.valid || (motors.valid_mask & 0x0FU) != 0x0FU) {
            return Status::InvalidCommand;
        }
        if (now < motors.timestamp_sample ||
            now - motors.timestamp_sample > config_.max_age_us) {
            return Status::Stale;
        }
        for (const float control : motors.control) {
            if (!std::isfinite(control) || control < 0.0F || control > 1.0F) {
                return Status::InvalidCommand;
            }
        }
        return Status::Ok;
    }

    void handle_armed_fault(
        const msg::ActuatorOutputFault fault,
        const std::uint64_t now) noexcept
    {
        if (!fault_active_) {
            fault_active_ = true;
            fault_started_at_ = now;
            publish_fault(fault, kAllChannels, now);
        } else if (now < fault_started_at_ ||
                   now - fault_started_at_ > config_.failsafe_hold_us) {
            (void)write_safe_state(Status::Stale, now);
        }
    }

    [[nodiscard]] Status write_safe_state(const Status reason, const std::uint64_t now) noexcept
    {
        if (write_all(config_.disarmed_us) != Status::Ok) {
            publish_fault(
                msg::ActuatorOutputFault::HardwareFailure, kAllChannels, now);
            return Status::HardwareError;
        }
        last_pulses_.fill(config_.disarmed_us);
        return reason;
    }

    [[nodiscard]] Status write_all(const std::uint16_t pulse) noexcept
    {
        Status result = Status::Ok;
        for (const std::uint8_t gpio : kGpio) {
            if (pwm_.set_pulse_width(gpio, pulse) != platform::PwmStatus::Ok) {
                result = Status::HardwareError;
            }
        }
        return result;
    }

    void disable_all() noexcept
    {
        for (const std::uint8_t gpio : kGpio) {
            (void)pwm_.disable_channel(gpio);
        }
    }

    void publish_fault(
        const msg::ActuatorOutputFault fault,
        const std::uint8_t channel,
        const std::uint64_t now) noexcept
    {
        if (error_count_ != std::numeric_limits<std::uint32_t>::max()) {
            ++error_count_;
        }
        msg::ActuatorOutputStatus event{};
        event.timestamp = now;
        event.timestamp_sample = now;
        event.fault = fault;
        event.error_count = error_count_;
        event.channel = channel;
        event.valid = true;
        (void)fault_topic_.publish(event);
    }

    void clear_fault_latch(const std::uint64_t now) noexcept
    {
        if (fault_active_) {
            fault_active_ = false;
            fault_started_at_ = 0U;
            msg::ActuatorOutputStatus event{};
            event.timestamp = now;
            event.timestamp_sample = now;
            event.fault = msg::ActuatorOutputFault::None;
            event.error_count = error_count_;
            event.channel = kAllChannels;
            event.valid = true;
            (void)fault_topic_.publish(event);
        }
    }

    platform::PwmTimer& pwm_;
    FaultTopic& fault_topic_;
    Config config_;
    std::array<std::uint16_t, 4U> last_pulses_{};
    std::uint64_t fault_started_at_{0U};
    std::uint64_t last_command_sample_{0U};
    std::uint32_t error_count_{0U};
    bool initialized_{false};
    bool fault_active_{false};
    bool has_valid_command_{false};
};

} // namespace shahbaz::drivers::pwm_out
