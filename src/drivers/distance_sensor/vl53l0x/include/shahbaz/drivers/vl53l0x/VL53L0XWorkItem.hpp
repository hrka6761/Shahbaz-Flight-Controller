/**
 * @file VL53L0XWorkItem.hpp
 * @brief Polling single-shot measurement state machine for the VL53L0X.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/drivers/vl53l0x/VL53L0X.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::drivers::vl53l0x {

/**
 * @brief Initializes, calibrates and polls one VL53L0X on the shared I2C queue.
 *
 * GPIO1/INT is deliberately not required: the worker polls RESULT_INTERRUPT_STATUS.
 * XSHUT is optional and is only configured when a GPIO backend was explicitly
 * supplied to VL53L0X. A valid distance is published only for ST RangeStatus 0,
 * a nonzero return-signal quality, an in-range distance and a fresh timestamp.
 */
class VL53L0XWorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;
    using SampleCallback = void (*)(void*, const msg::DistanceSensor&) noexcept;
    using DistanceTopic = middleware::uorb::Topic<msg::DistanceSensor>;

    enum class State : std::uint8_t {
        Stopped,
        WaitingForShutdownRelease,
        Initializing,
        WaitingForRange,
        WaitingForNextMeasurement,
        Fault
    };

    static constexpr platform::hrt_abstime kPowerUpDelayUs = 10000U;
    static constexpr platform::hrt_abstime kPollIntervalUs = 1000U;
    static constexpr platform::hrt_abstime kInitializationStepDelayUs = 1000U;
    static constexpr platform::hrt_abstime kMeasurementPeriodUs = 33000U;
    static constexpr platform::hrt_abstime kDefaultRangeTimeoutUs = 100000U;
    static constexpr platform::hrt_abstime kDefaultMaxSampleAgeUs = 100000U;

    VL53L0XWorkItem(
        middleware::work_queue::WorkQueue& queue,
        VL53L0X& sensor,
        ClockNow clock_now,
        void* clock_context,
        const std::uint16_t min_mm,
        const std::uint16_t max_mm,
        const platform::hrt_abstime max_sample_age_us = kDefaultMaxSampleAgeUs,
        const platform::hrt_abstime range_timeout_us = kDefaultRangeTimeoutUs,
        SampleCallback callback = nullptr,
        void* callback_context = nullptr) noexcept
        : WorkItem(queue, clock_now, clock_context),
          sensor_(sensor),
          clock_now_(clock_now),
          clock_context_(clock_context),
          min_mm_(min_mm),
          max_mm_(max_mm),
          max_sample_age_us_(max_sample_age_us),
          range_timeout_us_(range_timeout_us),
          callback_(callback),
          callback_context_(callback_context)
    {
    }

    VL53L0XWorkItem(
        middleware::work_queue::WorkQueue& queue,
        VL53L0X& sensor,
        ClockNow clock_now,
        void* clock_context,
        const std::uint16_t min_mm,
        const std::uint16_t max_mm,
        DistanceTopic& topic,
        const platform::hrt_abstime max_sample_age_us = kDefaultMaxSampleAgeUs,
        const platform::hrt_abstime range_timeout_us = kDefaultRangeTimeoutUs) noexcept
        : WorkItem(queue, clock_now, clock_context),
          sensor_(sensor),
          clock_now_(clock_now),
          clock_context_(clock_context),
          min_mm_(min_mm),
          max_mm_(max_mm),
          max_sample_age_us_(max_sample_age_us),
          range_timeout_us_(range_timeout_us),
          callback_(nullptr),
          callback_context_(nullptr),
          topic_(&topic)
    {
    }

    VL53L0XWorkItem(const VL53L0XWorkItem&) = delete;
    VL53L0XWorkItem& operator=(const VL53L0XWorkItem&) = delete;

    [[nodiscard]] Status start() noexcept
    {
        if (started_.load(std::memory_order_acquire) || clock_now_ == nullptr ||
            min_mm_ == 0U || max_mm_ <= min_mm_ || max_sample_age_us_ == 0U ||
            range_timeout_us_ == 0U ||
            (callback_ == nullptr && topic_ == nullptr)) {
            return Status::InvalidData;
        }

        sensor_.reset_state();
        if (sensor_.has_xshut()) {
            const Status shutdown = sensor_.set_shutdown(false);
            if (shutdown != Status::Ok) {
                last_status_.store(shutdown, std::memory_order_release);
                state_.store(State::Fault, std::memory_order_release);
                return shutdown;
            }
            state_.store(State::WaitingForShutdownRelease, std::memory_order_release);
            started_.store(true, std::memory_order_release);
            return schedule(kPowerUpDelayUs);
        }

        // Without a verified XSHUT connection, use the device already powered
        // by the board and allow its internal boot sequence to settle.
        state_.store(State::Initializing, std::memory_order_release);
        started_.store(true, std::memory_order_release);
        return schedule(kPowerUpDelayUs);
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        started_.store(false, std::memory_order_release);
        state_.store(State::Stopped, std::memory_order_release);
        const auto queue_status = ScheduleClear();
        if (sensor_.has_xshut()) {
            (void)sensor_.set_shutdown(true);
        }
        return queue_status == middleware::work_queue::WorkQueueStatus::NotScheduled
            ? middleware::work_queue::WorkQueueStatus::Ok
            : queue_status;
    }

    void Run() noexcept override
    {
        if (!started_.load(std::memory_order_acquire)) {
            return;
        }

        switch (state_.load(std::memory_order_acquire)) {
        case State::WaitingForShutdownRelease:
            if (sensor_.set_shutdown(true) != Status::Ok) {
                fail(Status::GpioError, 0xFFU);
                return;
            }
            state_.store(State::Initializing, std::memory_order_release);
            (void)schedule(kPowerUpDelayUs);
            return;

        case State::Initializing: {
            const Status init_status = sensor_.initialize_step();
            last_status_.store(init_status, std::memory_order_release);
            if (init_status == Status::Busy) {
                (void)schedule(kInitializationStepDelayUs);
                return;
            }
            if (init_status != Status::Ok) {
                fail(init_status, 0xFFU);
                return;
            }
            start_measurement();
            return;
        }

        case State::WaitingForRange:
            poll_range();
            return;

        case State::WaitingForNextMeasurement:
            start_measurement();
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
        fail(Status::InvalidData, 0xFFU);
        return Status::InvalidData;
    }

    void start_measurement() noexcept
    {
        const Status status = sensor_.start_single_shot();
        if (status != Status::Ok) {
            fail(status, 0xFFU);
            return;
        }
        range_started_at_ = clock_now_(clock_context_);
        state_.store(State::WaitingForRange, std::memory_order_release);
        (void)schedule(kPollIntervalUs);
    }

    void poll_range() noexcept
    {
        bool ready = false;
        const Status ready_status = sensor_.poll_measurement_ready(ready);
        const platform::hrt_abstime now = clock_now_(clock_context_);

        if (ready_status == Status::BusError || ready_status == Status::NotInitialized) {
            fail(ready_status, 0xFFU);
            return;
        }
        if (!ready) {
            if (now < range_started_at_ || now - range_started_at_ >= range_timeout_us_) {
                publish_invalid(now, range_started_at_, 0xFFU, 0U);
                last_status_.store(Status::Busy, std::memory_order_release);
                fail(Status::Busy, 0xFFU, false);
                return;
            }
            (void)schedule(kPollIntervalUs);
            return;
        }

        RangeReading reading{};
        const Status read_status = sensor_.read_measurement(reading);
        if (read_status == Status::BusError || read_status == Status::NotInitialized) {
            publish_invalid(now, range_started_at_, 0xFFU, 0U);
            fail(read_status, 0xFFU, false);
            return;
        }
        if (read_status != Status::Ok) {
            // A completed but invalid sensor result must replace any prior
            // valid sample instead of leaking the last known distance.
            publish_invalid(now, now, reading.range_status, reading.quality);
            last_status_.store(read_status, std::memory_order_release);
            state_.store(State::WaitingForNextMeasurement, std::memory_order_release);
            (void)schedule(kMeasurementPeriodUs);
            return;
        }

        msg::DistanceSensor sample{};
        const Status validation = VL53L0X::make_message(
            reading.range_status,
            reading.distance_mm,
            min_mm_,
            max_mm_,
            reading.quality,
            now, // I2C result is timestamped when the complete sample is read.
            now,
            max_sample_age_us_,
            sample);
        publish(sample);
        last_status_.store(validation, std::memory_order_release);

        state_.store(State::WaitingForNextMeasurement, std::memory_order_release);
        (void)schedule(kMeasurementPeriodUs);
    }

    void publish_invalid(
        const platform::hrt_abstime now,
        const platform::hrt_abstime sample_time,
        const std::uint8_t range_status,
        const std::uint8_t quality) noexcept
    {
        msg::DistanceSensor invalid{};
        invalid.timestamp = now;
        invalid.timestamp_sample = sample_time;
        invalid.range_status = range_status;
        invalid.signal_quality = quality;
        invalid.valid = false;
        publish(invalid);
    }

    void publish(const msg::DistanceSensor& sample) noexcept
    {
        if (topic_ != nullptr) {
            (void)topic_->publish(sample);
        } else if (callback_ != nullptr) {
            callback_(callback_context_, sample);
        }
        if (sample.valid) {
            successful_samples_.fetch_add(1U, std::memory_order_relaxed);
        }
    }

    void fail(
        const Status status,
        const std::uint8_t invalid_range_status,
        const bool publish_sample = true) noexcept
    {
        if (publish_sample) {
            const auto now = clock_now_ != nullptr ? clock_now_(clock_context_) : 0U;
            publish_invalid(now, range_started_at_, invalid_range_status, 0U);
        }
        (void)ScheduleClear();
        started_.store(false, std::memory_order_release);
        state_.store(State::Fault, std::memory_order_release);
        last_status_.store(status, std::memory_order_release);
    }

    VL53L0X& sensor_;
    ClockNow clock_now_;
    void* clock_context_;
    std::uint16_t min_mm_;
    std::uint16_t max_mm_;
    platform::hrt_abstime max_sample_age_us_;
    platform::hrt_abstime range_timeout_us_;
    SampleCallback callback_;
    void* callback_context_;
    DistanceTopic* topic_{nullptr};
    std::atomic<State> state_{State::Stopped};
    std::atomic<Status> last_status_{Status::NotInitialized};
    std::atomic<bool> started_{false};
    std::atomic<std::uint32_t> successful_samples_{0U};
    platform::hrt_abstime range_started_at_{0U};
};

} // namespace shahbaz::drivers::vl53l0x
