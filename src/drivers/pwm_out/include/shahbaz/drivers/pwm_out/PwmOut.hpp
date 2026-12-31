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
    HardwareError,
    AlreadyInitialized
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

    [[nodiscard]] Status configure(const Config& config) noexcept
    {
        if (initialized_ || has_configured_channels()) {
            return Status::AlreadyInitialized;
        }
        if (!valid_config(config)) {
            return Status::InvalidConfig;
        }
        config_ = config;
        return Status::Ok;
    }

    [[nodiscard]] Status init() noexcept
    {
        if (initialized_ || has_configured_channels()) {
            return Status::AlreadyInitialized;
        }
        if (!valid_config(config_)) {
            return Status::InvalidConfig;
        }

        for (std::size_t index = 0U; index < kGpio.size(); ++index) {
            if (pwm_.configure_channel(
                    kGpio[index], config_.frequency_hz,
                    config_.min_us, config_.max_us) != platform::PwmStatus::Ok) {
                (void)disable_all();
                return Status::HardwareError;
            }
            configured_channels_[index] = true;
        }

        if (write_all(config_.disarmed_us) != Status::Ok) {
            publish_fault(msg::ActuatorOutputFault::HardwareFailure, kAllChannels, 0U);
            (void)disable_all();
            return Status::HardwareError;
        }

        last_pulses_.fill(config_.disarmed_us);
        initialized_ = true;
        return Status::Ok;
    }

    /**
     * @brief Stop output updates, request the calibrated disarmed pulse and disable every channel.
     *
     * A failed disable keeps that channel tracked so shutdown can be retried.
     * AppRuntime must not destroy the platform backend while this returns an error.
     */
    [[nodiscard]] Status shutdown(const std::uint64_t now) noexcept
    {
        if (!has_configured_channels()) {
            initialized_ = false;
            has_valid_command_ = false;
            fault_active_ = false;
            return Status::Ok;
        }

        Status safe_status = Status::Ok;
        if (initialized_) {
            const Status result = write_safe_state(Status::Disarmed, now);
            if (result != Status::Disarmed) {
                safe_status = Status::HardwareError;
            }
        }

        const bool all_disabled = disable_all();
        initialized_ = false;
        has_valid_command_ = false;
        last_command_sample_ = 0U;
        fault_active_ = false;
        fault_started_at_ = 0U;

        if (!all_disabled) {
            publish_fault(msg::ActuatorOutputFault::HardwareFailure, kAllChannels, now);
            return Status::HardwareError;
        }
        return safe_status;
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
    [[nodiscard]] static bool valid_config(const Config& config) noexcept
    {
        return config.frequency_hz != 0U &&
            config.min_us != 0U &&
            config.min_us <= config.idle_us &&
            config.idle_us <= config.max_us &&
            config.disarmed_us >= config.min_us &&
            config.disarmed_us <= config.max_us &&
            config.max_age_us != 0U &&
            config.failsafe_hold_us != 0U;
    }

    [[nodiscard]] bool has_configured_channels() const noexcept
    {
        for (const bool configured : configured_channels_) {
            if (configured) {
                return true;
            }
        }
        return false;
    }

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

    [[nodiscard]] bool disable_all() noexcept
    {
        bool all_disabled = true;
        for (std::size_t index = 0U; index < kGpio.size(); ++index) {
            // Attempt every output after a partial configuration failure. A
            // backend may have partially configured a channel before returning
            // an error; NotInitialized means there is no active channel to stop.
            const platform::PwmStatus status = pwm_.disable_channel(kGpio[index]);
            if (status == platform::PwmStatus::Ok ||
                status == platform::PwmStatus::NotInitialized) {
                configured_channels_[index] = false;
            } else {
                configured_channels_[index] = true;
                all_disabled = false;
            }
        }
        return all_disabled;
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
    std::array<bool, 4U> configured_channels_{};
    std::array<std::uint16_t, 4U> last_pulses_{};
    std::uint64_t fault_started_at_{0U};
    std::uint64_t last_command_sample_{0U};
    std::uint32_t error_count_{0U};
    bool initialized_{false};
    bool fault_active_{false};
    bool has_valid_command_{false};
};

} // namespace shahbaz::drivers::pwm_out
