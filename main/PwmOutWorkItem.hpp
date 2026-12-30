/**
 * @file PwmOutWorkItem.hpp
 * @brief Stale-safe consumer of ActuatorMotors/ActuatorArmed for calibrated PWM.
 */
#pragma once

#include <cstdint>
#include <limits>

#include "FlightTopics.hpp"
#include "shahbaz/drivers/pwm_out/PwmOut.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::app {

/** @brief Result of starting/stopping the PWM output WorkItem. */
enum class PwmOutWorkItemStatus : std::uint8_t {
    Ok,
    InvalidState,
    SchedulerFailure,
    OutputFailure
};

/**
 * @brief Drives the PwmOut safety gate from uORB topics at 1 kHz.
 *
 * The WorkItem cannot choose an ESC frequency or pulse calibration. The caller
 * must inject a physically approved Config into PwmOut before starting this
 * item. No output is configured or enabled by AppRuntime boot.
 *
 * ActuatorArmed is independently freshness-checked. A missing/stale arm state
 * is treated as disarmed. ActuatorMotors is passed only when a new topic sample
 * arrives; PwmOut::poll runs on every tick to bound stale-command behavior.
 */
class PwmOutWorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    static constexpr std::uint32_t kRunIntervalUs = 1000U;

    PwmOutWorkItem(
        middleware::work_queue::WorkQueue& queue,
        drivers::pwm_out::PwmOut& output,
        FlightTopics& topics,
        platform::Mutex& state_mutex,
        ClockNow clock_now,
        void* clock_context) noexcept
        : WorkItem(queue, clock_now, clock_context),
          output_(output),
          state_mutex_(state_mutex),
          armed_subscription_(topics.actuator_armed),
          motors_subscription_(topics.actuator_motors),
          clock_now_(clock_now),
          clock_context_(clock_context)
    {
    }

    PwmOutWorkItem(const PwmOutWorkItem&) = delete;
    PwmOutWorkItem& operator=(const PwmOutWorkItem&) = delete;

    [[nodiscard]] PwmOutWorkItemStatus start(
        const std::uint64_t armed_state_max_age_us) noexcept
    {
        if (clock_now_ == nullptr || !output_.initialized() ||
            armed_state_max_age_us == 0U ||
            armed_subscription_.status() != middleware::uorb::TopicStatus::Ok ||
            motors_subscription_.status() != middleware::uorb::TopicStatus::Ok) {
            return PwmOutWorkItemStatus::InvalidState;
        }

        platform::LockGuard guard(state_mutex_);
        if (active_) {
            return PwmOutWorkItemStatus::InvalidState;
        }
        armed_state_max_age_us_ = armed_state_max_age_us;
        armed_state_ = {};
        motors_ = {};
        have_armed_state_ = false;
        last_run_us_ = 0U;
        clock_error_count_ = 0U;
        scheduler_error_count_ = 0U;
        shutdown_error_count_ = 0U;
        active_ = true;

        const auto status = ScheduleOnInterval(kRunIntervalUs);
        if (status != middleware::work_queue::WorkQueueStatus::Ok) {
            active_ = false;
            (void)ScheduleClear();
            return PwmOutWorkItemStatus::SchedulerFailure;
        }
        return PwmOutWorkItemStatus::Ok;
    }

    [[nodiscard]] PwmOutWorkItemStatus stop() noexcept
    {
        {
            platform::LockGuard guard(state_mutex_);
            active_ = false;
        }

        const auto schedule_status = ScheduleClear();
        if (schedule_status != middleware::work_queue::WorkQueueStatus::Ok &&
            schedule_status != middleware::work_queue::WorkQueueStatus::NotScheduled) {
            return PwmOutWorkItemStatus::SchedulerFailure;
        }

        // Keep the state lock while touching hardware so an already
        // dequeued Run() cannot race the final safe-output/disable sequence.
        platform::LockGuard guard(state_mutex_);
        const platform::hrt_abstime now =
            clock_now_ != nullptr ? clock_now_(clock_context_) : 0U;
        if (output_.shutdown(now) != drivers::pwm_out::Status::Ok) {
            increment_saturating(shutdown_error_count_);
            return PwmOutWorkItemStatus::OutputFailure;
        }
        return PwmOutWorkItemStatus::Ok;
    }

    [[nodiscard]] bool active() const noexcept
    {
        platform::LockGuard guard(state_mutex_);
        return active_;
    }

    [[nodiscard]] std::uint32_t clock_error_count() const noexcept
    {
        platform::LockGuard guard(state_mutex_);
        return clock_error_count_;
    }

    [[nodiscard]] std::uint32_t scheduler_error_count() const noexcept
    {
        platform::LockGuard guard(state_mutex_);
        return scheduler_error_count_;
    }

    [[nodiscard]] std::uint32_t shutdown_error_count() const noexcept
    {
        platform::LockGuard guard(state_mutex_);
        return shutdown_error_count_;
    }

    void Run() noexcept override
    {
        platform::LockGuard guard(state_mutex_);
        if (!active_) {
            return;
        }

        const platform::hrt_abstime now = clock_now_(clock_context_);
        if (now == 0U || (last_run_us_ != 0U && now < last_run_us_)) {
            increment_saturating(clock_error_count_);
            last_run_us_ = now;
            const msg::ActuatorArmed disarmed{};
            (void)output_.poll(now, disarmed);
            schedule_next(now);
            return;
        }
        last_run_us_ = now;

        if (armed_subscription_.update(armed_state_)) {
            have_armed_state_ = true;
        }

        const msg::ActuatorArmed effective_armed = fresh_armed_state(now);
        const bool new_motor_sample = motors_subscription_.update(motors_);
        if (new_motor_sample) {
            (void)output_.update(motors_, effective_armed, now);
        } else {
            (void)output_.poll(now, effective_armed);
        }

        schedule_next(now);
    }

private:
    static void increment_saturating(std::uint32_t& value) noexcept
    {
        if (value != std::numeric_limits<std::uint32_t>::max()) {
            ++value;
        }
    }

    [[nodiscard]] msg::ActuatorArmed fresh_armed_state(
        const platform::hrt_abstime now) const noexcept
    {
        if (!have_armed_state_ || !armed_state_.valid ||
            armed_state_.timestamp_sample == 0U ||
            now < armed_state_.timestamp_sample ||
            now - armed_state_.timestamp_sample > armed_state_max_age_us_) {
            return msg::ActuatorArmed{};
        }
        return armed_state_;
    }

    void schedule_next(const platform::hrt_abstime now) noexcept
    {
        if (ScheduleOnInterval(kRunIntervalUs) ==
            middleware::work_queue::WorkQueueStatus::Ok) {
            return;
        }

        active_ = false;
        increment_saturating(scheduler_error_count_);
        if (output_.shutdown(now) != drivers::pwm_out::Status::Ok) {
            increment_saturating(shutdown_error_count_);
        }
        (void)ScheduleClear();
    }

    drivers::pwm_out::PwmOut& output_;
    platform::Mutex& state_mutex_;
    middleware::uorb::Subscription<msg::ActuatorArmed> armed_subscription_;
    middleware::uorb::Subscription<msg::ActuatorMotors> motors_subscription_;
    ClockNow clock_now_{nullptr};
    void* clock_context_{nullptr};
    msg::ActuatorArmed armed_state_{};
    msg::ActuatorMotors motors_{};
    std::uint64_t armed_state_max_age_us_{0U};
    std::uint64_t last_run_us_{0U};
    std::uint32_t clock_error_count_{0U};
    std::uint32_t scheduler_error_count_{0U};
    std::uint32_t shutdown_error_count_{0U};
    bool have_armed_state_{false};
    bool active_{false};
};

} // namespace shahbaz::app
