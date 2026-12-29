/**
 * @file MS5611WorkItem.hpp
 * @brief Nonblocking D2-to-D1 conversion state machine for the MS5611.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/drivers/ms5611/MS5611.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::drivers::ms5611 {

/**
 * @brief Drives reset/PROM, D2 temperature, and D1 pressure on the I2C WorkQueue.
 *
 * Each conversion wait is a WorkQueue deadline; Run() never sleeps. A complete
 * valid SensorBaro is passed to the callback in task context. The caller can
 * forward it to uORB with Topic<msg::SensorBaro>::publish(). Any bus, PROM,
 * ADC, calculation, or scheduling error moves the worker to Fault and emits
 * no valid measurement.
 */
class MS5611WorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;
    using SampleCallback = void (*)(void* context, const msg::SensorBaro& sample) noexcept;
    using BaroTopic = middleware::uorb::Topic<msg::SensorBaro>;

    enum class State : std::uint8_t {
        Stopped,
        WaitingForReset,
        WaitingForTemperature,
        WaitingForPressure,
        Fault
    };

    MS5611WorkItem(
        middleware::work_queue::WorkQueue& queue,
        MS5611& sensor,
        ClockNow clock_now,
        void* clock_context,
        SampleCallback callback,
        void* callback_context = nullptr,
        const Oversampling oversampling = Oversampling::Osr1024) noexcept
        : WorkItem(queue, clock_now, clock_context),
          sensor_(sensor),
          clock_now_(clock_now),
          clock_context_(clock_context),
          callback_(callback),
          callback_context_(callback_context),
          oversampling_(oversampling)
    {
    }

    /** @brief Construct a worker that publishes directly to the SensorBaro uORB topic. */
    MS5611WorkItem(
        middleware::work_queue::WorkQueue& queue,
        MS5611& sensor,
        ClockNow clock_now,
        void* clock_context,
        BaroTopic& topic,
        const Oversampling oversampling = Oversampling::Osr1024) noexcept
        : WorkItem(queue, clock_now, clock_context),
          sensor_(sensor),
          clock_now_(clock_now),
          clock_context_(clock_context),
          callback_(nullptr),
          callback_context_(nullptr),
          topic_(&topic),
          oversampling_(oversampling)
    {
    }

    MS5611WorkItem(const MS5611WorkItem&) = delete;
    MS5611WorkItem& operator=(const MS5611WorkItem&) = delete;

    /** @brief Reset the sensor and schedule PROM access after its reload interval. */
    [[nodiscard]] Status start() noexcept
    {
        if (started_.load(std::memory_order_acquire) ||
            clock_now_ == nullptr || (callback_ == nullptr && topic_ == nullptr) ||
            MS5611::conversion_delay_us(oversampling_) == 0U) {
            return Status::InvalidData;
        }

        const Status reset_status = sensor_.reset();
        if (reset_status != Status::Ok) {
            last_status_.store(reset_status, std::memory_order_release);
            state_.store(State::Fault, std::memory_order_release);
            return reset_status;
        }

        started_.store(true, std::memory_order_release);
        state_.store(State::WaitingForReset, std::memory_order_release);
        const auto schedule_status = ScheduleDelayed(MS5611::kResetDelayUs);
        if (schedule_status != middleware::work_queue::WorkQueueStatus::Ok) {
            (void)ScheduleClear();
            started_.store(false, std::memory_order_release);
            state_.store(State::Fault, std::memory_order_release);
            last_status_.store(Status::ScheduleError, std::memory_order_release);
            return Status::ScheduleError;
        }
        last_status_.store(Status::Ok, std::memory_order_release);
        return Status::Ok;
    }

    /** @brief Cancel future conversions. Call after disabling any queue runner. */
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

        Status status = Status::Ok;
        switch (state_.load(std::memory_order_acquire)) {
        case State::WaitingForReset:
            status = sensor_.read_prom();
            if (status == Status::Ok) {
                status = sensor_.start_temperature(oversampling_);
            }
            if (status == Status::Ok) {
                status = schedule_conversion(State::WaitingForTemperature);
            }
            break;

        case State::WaitingForTemperature: {
            std::uint32_t d2 = 0U;
            status = sensor_.read_adc(d2);
            if (status == Status::Ok) {
                sensor_.set_d2(d2);
                status = sensor_.start_pressure(oversampling_);
            }
            if (status == Status::Ok) {
                status = schedule_conversion(State::WaitingForPressure);
            }
            break;
        }

        case State::WaitingForPressure: {
            std::uint32_t d1 = 0U;
            status = sensor_.read_adc(d1);
            if (status == Status::Ok) {
                Reading reading{};
                status = sensor_.calculate(d1, reading);
                if (status == Status::Ok && reading.valid) {
                    const platform::hrt_abstime sample_time = clock_now_(clock_context_);
                    msg::SensorBaro sample{};
                    sample.timestamp = sample_time;
                    sample.timestamp_sample = sample_time;
                    sample.pressure_pa = reading.pressure_pa;
                    sample.temperature_c = reading.temperature_c;
                    sample.valid = true;
                    if (topic_ != nullptr) {
                        (void)topic_->publish(sample);
                    } else {
                        callback_(callback_context_, sample);
                    }
                    successful_samples_.fetch_add(1U, std::memory_order_relaxed);
                } else if (status == Status::Ok) {
                    status = Status::InvalidData;
                }
            }
            if (status == Status::Ok) {
                status = sensor_.start_temperature(oversampling_);
            }
            if (status == Status::Ok) {
                status = schedule_conversion(State::WaitingForTemperature);
            }
            break;
        }

        case State::Stopped:
        case State::Fault:
        default:
            return;
        }

        if (status != Status::Ok) {
            fail(status);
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
    [[nodiscard]] Status schedule_conversion(const State next_state) noexcept
    {
        state_.store(next_state, std::memory_order_release);
        return ScheduleDelayed(MS5611::conversion_delay_us(oversampling_)) ==
                       middleware::work_queue::WorkQueueStatus::Ok
            ? Status::Ok
            : Status::ScheduleError;
    }

    void fail(const Status status) noexcept
    {
        (void)ScheduleClear();
        started_.store(false, std::memory_order_release);
        state_.store(State::Fault, std::memory_order_release);
        last_status_.store(status, std::memory_order_release);
    }

    MS5611& sensor_;
    ClockNow clock_now_;
    void* clock_context_;
    SampleCallback callback_;
    void* callback_context_;
    BaroTopic* topic_{nullptr};
    Oversampling oversampling_;
    std::atomic<State> state_{State::Stopped};
    std::atomic<Status> last_status_{Status::NotInitialized};
    std::atomic<bool> started_{false};
    std::atomic<std::uint32_t> successful_samples_{0U};
};

} // namespace shahbaz::drivers::ms5611
