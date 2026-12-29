/**
 * @file SHT30WorkItem.hpp
 * @brief Periodic, nonblocking SHT30 sampling on the shared sensor WorkQueue.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/drivers/sht30/SHT30.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::drivers::sht30 {

/**
 * @brief Schedules high-repeatability conversions and publishes SensorHygrometer.
 *
 * The 15 ms conversion wait is a WorkQueue deadline; Run() never sleeps. Failed
 * I2C reads or CRC checks publish an invalid message with NaN payload defaults
 * and the worker continues at the configured sample period. This environmental
 * topic is not an input to flight control or MS5611 compensation.
 */
class SHT30WorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;
    using SampleCallback = void (*)(void*, const msg::SensorHygrometer&) noexcept;
    using HygrometerTopic = middleware::uorb::Topic<msg::SensorHygrometer>;

    enum class State : std::uint8_t {
        Stopped,
        WaitingForConversion,
        WaitingForNextMeasurement,
        Fault
    };

    static constexpr platform::hrt_abstime kConversionDelayUs =
        SHT30::kHighRepeatabilityMaxConversionUs;
    static constexpr platform::hrt_abstime kDefaultSamplePeriodUs = 100000U;
    static constexpr platform::hrt_abstime kDefaultRetryDelayUs = 100000U;

    SHT30WorkItem(
        middleware::work_queue::WorkQueue& queue,
        SHT30& sensor,
        ClockNow clock_now,
        void* clock_context,
        SampleCallback callback,
        void* callback_context = nullptr,
        const platform::hrt_abstime sample_period_us = kDefaultSamplePeriodUs,
        const platform::hrt_abstime retry_delay_us = kDefaultRetryDelayUs) noexcept
        : WorkItem(queue, clock_now, clock_context),
          sensor_(sensor),
          clock_now_(clock_now),
          clock_context_(clock_context),
          callback_(callback),
          callback_context_(callback_context),
          sample_period_us_(sample_period_us),
          retry_delay_us_(retry_delay_us)
    {
    }

    /** @brief Construct a worker that publishes directly to SensorHygrometer uORB. */
    SHT30WorkItem(
        middleware::work_queue::WorkQueue& queue,
        SHT30& sensor,
        ClockNow clock_now,
        void* clock_context,
        HygrometerTopic& topic,
        const platform::hrt_abstime sample_period_us = kDefaultSamplePeriodUs,
        const platform::hrt_abstime retry_delay_us = kDefaultRetryDelayUs) noexcept
        : WorkItem(queue, clock_now, clock_context),
          sensor_(sensor),
          clock_now_(clock_now),
          clock_context_(clock_context),
          callback_(nullptr),
          callback_context_(nullptr),
          topic_(&topic),
          sample_period_us_(sample_period_us),
          retry_delay_us_(retry_delay_us)
    {
    }

    SHT30WorkItem(const SHT30WorkItem&) = delete;
    SHT30WorkItem& operator=(const SHT30WorkItem&) = delete;

    /** @brief Start one conversion and queue its completion after the datasheet delay. */
    [[nodiscard]] Status start() noexcept
    {
        if (started_.load(std::memory_order_acquire) ||
            clock_now_ == nullptr ||
            (callback_ == nullptr && topic_ == nullptr) ||
            !sensor_.configuration_valid() ||
            sample_period_us_ < kConversionDelayUs ||
            retry_delay_us_ == 0U) {
            return Status::InvalidArgument;
        }

        const platform::hrt_abstime now = clock_now_(clock_context_);
        const Status status = sensor_.start_measurement();
        if (status != Status::Ok) {
            last_status_.store(status, std::memory_order_release);
            state_.store(State::Fault, std::memory_order_release);
            return status;
        }

        measurement_started_at_ = now;
        started_.store(true, std::memory_order_release);
        state_.store(State::WaitingForConversion, std::memory_order_release);
        return schedule(kConversionDelayUs);
    }

    /** @brief Cancel future samples. Call after disabling any queue runner. */
    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        started_.store(false, std::memory_order_release);
        state_.store(State::Stopped, std::memory_order_release);
        const auto status = ScheduleClear();
        return status == middleware::work_queue::WorkQueueStatus::NotScheduled
            ? middleware::work_queue::WorkQueueStatus::Ok
            : status;
    }

    void Run() noexcept override
    {
        if (!started_.load(std::memory_order_acquire)) {
            return;
        }

        switch (state_.load(std::memory_order_acquire)) {
        case State::WaitingForConversion:
            complete_measurement();
            return;

        case State::WaitingForNextMeasurement:
            begin_next_measurement();
            return;

        case State::Stopped:
        case State::Fault:
        default:
            return;
        }
    }

    [[nodiscard]] State state() const noexcept
    {
        return state_.load(std::memory_order_acquire);
    }

    [[nodiscard]] Status last_status() const noexcept
    {
        return last_status_.load(std::memory_order_acquire);
    }

    [[nodiscard]] std::uint32_t successful_samples() const noexcept
    {
        return successful_samples_.load(std::memory_order_relaxed);
    }

    [[nodiscard]] bool started() const noexcept
    {
        return started_.load(std::memory_order_acquire);
    }

private:
    [[nodiscard]] Status schedule(const platform::hrt_abstime delay_us) noexcept
    {
        if (ScheduleDelayed(delay_us) == middleware::work_queue::WorkQueueStatus::Ok) {
            return Status::Ok;
        }
        fail(Status::ScheduleError);
        return Status::ScheduleError;
    }

    void complete_measurement() noexcept
    {
        msg::SensorHygrometer sample{};
        const Status status = sensor_.read(sample, measurement_started_at_);
        const platform::hrt_abstime now = clock_now_(clock_context_);

        if (status == Status::Ok && sample.valid) {
            sample.timestamp = now;
            sample.timestamp_sample = measurement_started_at_;
            publish(sample);
            successful_samples_.fetch_add(1U, std::memory_order_relaxed);
        } else {
            publish_invalid(now, measurement_started_at_);
        }

        last_status_.store(status, std::memory_order_release);
        state_.store(State::WaitingForNextMeasurement, std::memory_order_release);
        const platform::hrt_abstime delay =
            sample_period_us_ > kConversionDelayUs
                ? sample_period_us_ - kConversionDelayUs
                : 0U;
        (void)schedule(delay);
    }

    void begin_next_measurement() noexcept
    {
        const platform::hrt_abstime now = clock_now_(clock_context_);
        const Status status = sensor_.start_measurement();
        if (status != Status::Ok) {
            publish_invalid(now, now);
            last_status_.store(status, std::memory_order_release);
            (void)schedule(retry_delay_us_);
            return;
        }

        measurement_started_at_ = now;
        state_.store(State::WaitingForConversion, std::memory_order_release);
        (void)schedule(kConversionDelayUs);
    }

    void publish_invalid(
        const platform::hrt_abstime now,
        const platform::hrt_abstime sample_time) noexcept
    {
        msg::SensorHygrometer invalid{};
        invalid.timestamp = now;
        invalid.timestamp_sample = sample_time;
        publish(invalid);
    }

    void publish(const msg::SensorHygrometer& sample) noexcept
    {
        if (topic_ != nullptr) {
            (void)topic_->publish(sample);
        } else if (callback_ != nullptr) {
            callback_(callback_context_, sample);
        }
    }

    void fail(const Status status) noexcept
    {
        (void)ScheduleClear();
        started_.store(false, std::memory_order_release);
        state_.store(State::Fault, std::memory_order_release);
        last_status_.store(status, std::memory_order_release);
    }

    SHT30& sensor_;
    ClockNow clock_now_;
    void* clock_context_;
    SampleCallback callback_;
    void* callback_context_;
    HygrometerTopic* topic_{nullptr};
    platform::hrt_abstime sample_period_us_;
    platform::hrt_abstime retry_delay_us_;
    platform::hrt_abstime measurement_started_at_{0U};
    std::atomic<State> state_{State::Stopped};
    std::atomic<Status> last_status_{Status::NotInitialized};
    std::atomic<bool> started_{false};
    std::atomic<std::uint32_t> successful_samples_{0U};
};

} // namespace shahbaz::drivers::sht30
