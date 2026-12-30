/**
 * @file RateControlTiming.hpp
 * @brief Fixed-storage timing and overrun metrics for the rate-control work item.
 */
#pragma once

#include <atomic>
#include <cstdint>
#include <limits>

namespace shahbaz::modules::mc_rate_control {

static_assert(
    std::atomic<std::uint32_t>::is_always_lock_free,
    "RateControl timing metrics require lock-free 32-bit atomics");

struct RateControlTimingSnapshot final {
    std::uint32_t nominal_period_us{0U};
    std::uint32_t sample_count{0U};
    std::uint32_t last_period_us{0U};
    std::uint32_t last_execution_us{0U};
    std::uint32_t max_jitter_us{0U};
    std::uint32_t max_execution_us{0U};
    std::uint32_t overrun_count{0U};
    std::uint32_t period_overrun_count{0U};
    std::uint32_t execution_overrun_count{0U};
    std::uint32_t clock_error_count{0U};
    bool valid{false};
    bool period_valid{false};
};

/**
 * @brief Measures the rate-loop start interval and execution duration.
 *
 * The monitor is single-writer: RateControlModule::Run() is serialized by its
 * WorkQueue. All shared counters are 32-bit lock-free atomics; no 64-bit atomic,
 * allocation, mutex, or logging is used on the control path.
 *
 * Jitter is max(abs(start-to-start interval - nominal period)).
 * A period overrun is an observed start interval greater than nominal_period_us.
 * An execution overrun is a Run() duration greater than nominal_period_us.
 * overrun_count counts a sample once if either condition occurs.
 */
class RateControlTiming final {
public:
    explicit RateControlTiming(const std::uint32_t nominal_period_us = 1000U) noexcept
        : nominal_period_us_(nominal_period_us)
    {
    }

    RateControlTiming(const RateControlTiming&) = delete;
    RateControlTiming& operator=(const RateControlTiming&) = delete;

    [[nodiscard]] bool valid() const noexcept
    {
        return nominal_period_us_ > 0U;
    }

    void record(
        const std::uint64_t start_time_us,
        const std::uint64_t end_time_us) noexcept
    {
        if (!valid()) {
            return;
        }

        // A single writer brackets updates so the low-rate supervisor can
        // obtain a coherent snapshot without blocking the rate-control task.
        sequence_.fetch_add(1U, std::memory_order_acq_rel);
        increment_saturating(sample_count_);

        bool period_overrun = false;
        bool execution_overrun = false;

        if (end_time_us < start_time_us) {
            increment_saturating(clock_error_count_);
            period_valid_.store(0U, std::memory_order_relaxed);
            last_period_us_.store(0U, std::memory_order_relaxed);
            last_execution_us_.store(0U, std::memory_order_relaxed);
            have_previous_start_ = false;
        } else {
            const std::uint64_t execution_us = end_time_us - start_time_us;
            if (execution_us > std::numeric_limits<std::uint32_t>::max()) {
                increment_saturating(clock_error_count_);
                last_execution_us_.store(0U, std::memory_order_relaxed);
            } else {
                const auto execution = static_cast<std::uint32_t>(execution_us);
                last_execution_us_.store(execution, std::memory_order_relaxed);
                update_max(max_execution_us_, execution);
                execution_overrun = execution > nominal_period_us_;
            }

            if (have_previous_start_) {
                if (start_time_us < previous_start_us_) {
                    increment_saturating(clock_error_count_);
                    period_valid_.store(0U, std::memory_order_relaxed);
                    last_period_us_.store(0U, std::memory_order_relaxed);
                } else {
                    const std::uint64_t period_us = start_time_us - previous_start_us_;
                    if (period_us > std::numeric_limits<std::uint32_t>::max()) {
                        increment_saturating(clock_error_count_);
                        period_valid_.store(0U, std::memory_order_relaxed);
                        last_period_us_.store(0U, std::memory_order_relaxed);
                    } else {
                        const auto period = static_cast<std::uint32_t>(period_us);
                        last_period_us_.store(period, std::memory_order_relaxed);
                        period_valid_.store(1U, std::memory_order_relaxed);
                        const std::uint32_t jitter = period > nominal_period_us_
                            ? period - nominal_period_us_
                            : nominal_period_us_ - period;
                        update_max(max_jitter_us_, jitter);
                        period_overrun = period > nominal_period_us_;
                    }
                }
            } else {
                period_valid_.store(0U, std::memory_order_relaxed);
                last_period_us_.store(0U, std::memory_order_relaxed);
            }

            previous_start_us_ = start_time_us;
            have_previous_start_ = true;
        }

        if (period_overrun) {
            increment_saturating(period_overrun_count_);
        }
        if (execution_overrun) {
            increment_saturating(execution_overrun_count_);
        }
        if (period_overrun || execution_overrun) {
            increment_saturating(overrun_count_);
        }

        sequence_.fetch_add(1U, std::memory_order_release);
    }

    [[nodiscard]] RateControlTimingSnapshot snapshot() const noexcept
    {
        RateControlTimingSnapshot result{};
        for (;;) {
            const std::uint32_t before = sequence_.load(std::memory_order_acquire);
            if ((before & 1U) != 0U) {
                continue;
            }

            result.nominal_period_us = nominal_period_us_;
            result.sample_count = sample_count_.load(std::memory_order_relaxed);
            result.last_period_us = last_period_us_.load(std::memory_order_relaxed);
            result.last_execution_us =
                last_execution_us_.load(std::memory_order_relaxed);
            result.max_jitter_us = max_jitter_us_.load(std::memory_order_relaxed);
            result.max_execution_us = max_execution_us_.load(std::memory_order_relaxed);
            result.overrun_count = overrun_count_.load(std::memory_order_relaxed);
            result.period_overrun_count =
                period_overrun_count_.load(std::memory_order_relaxed);
            result.execution_overrun_count =
                execution_overrun_count_.load(std::memory_order_relaxed);
            result.clock_error_count = clock_error_count_.load(std::memory_order_relaxed);
            result.period_valid = period_valid_.load(std::memory_order_relaxed) != 0U;
            result.valid = valid();

            const std::uint32_t after = sequence_.load(std::memory_order_acquire);
            if (before == after) {
                return result;
            }
        }
    }

private:
    static void increment_saturating(std::atomic<std::uint32_t>& counter) noexcept
    {
        std::uint32_t current = counter.load(std::memory_order_relaxed);
        while (current != std::numeric_limits<std::uint32_t>::max() &&
               !counter.compare_exchange_weak(
                   current, current + 1U,
                   std::memory_order_relaxed, std::memory_order_relaxed)) {
        }
    }

    static void update_max(
        std::atomic<std::uint32_t>& target,
        const std::uint32_t value) noexcept
    {
        std::uint32_t current = target.load(std::memory_order_relaxed);
        while (current < value &&
               !target.compare_exchange_weak(
                   current, value,
                   std::memory_order_relaxed, std::memory_order_relaxed)) {
        }
    }

    const std::uint32_t nominal_period_us_{1000U};
    std::atomic<std::uint32_t> sequence_{0U};
    std::atomic<std::uint32_t> sample_count_{0U};
    std::atomic<std::uint32_t> last_period_us_{0U};
    std::atomic<std::uint32_t> period_valid_{0U};
    std::atomic<std::uint32_t> last_execution_us_{0U};
    std::atomic<std::uint32_t> max_jitter_us_{0U};
    std::atomic<std::uint32_t> max_execution_us_{0U};
    std::atomic<std::uint32_t> overrun_count_{0U};
    std::atomic<std::uint32_t> period_overrun_count_{0U};
    std::atomic<std::uint32_t> execution_overrun_count_{0U};
    std::atomic<std::uint32_t> clock_error_count_{0U};
    std::uint64_t previous_start_us_{0U};
    bool have_previous_start_{false};
};

} // namespace shahbaz::modules::mc_rate_control
