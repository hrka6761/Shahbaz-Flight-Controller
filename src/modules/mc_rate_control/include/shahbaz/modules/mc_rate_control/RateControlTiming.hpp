/**
 * @file RateControlTiming.hpp
 * @brief Fixed-storage timing and overrun metrics for the rate-control work item.
 */
#pragma once

#include <cstdint>
#include <limits>

#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::modules::mc_rate_control {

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
 * One RateControl WorkQueue task is the sole writer. The low-rate supervisor
 * reads snapshots from another core. Both operations use a dedicated,
 * platform-provided bounded critical section. ESP32-S3 uses its portMUX backend;
 * Host tests use a mutex-backed fake. No C++ atomics, heap allocation, logging,
 * or dynamically-sized storage are used by the monitor.
 *
 * Jitter is max(abs(start-to-start interval - nominal_period_us)).
 * A period overrun is an observed start interval greater than nominal_period_us.
 * An execution overrun is a Run() duration greater than nominal_period_us.
 * overrun_count counts a sample once if either condition occurs.
 */
class RateControlTiming final {
public:
    explicit RateControlTiming(
        platform::IsrCriticalSection& critical_section,
        const std::uint32_t nominal_period_us = 1000U) noexcept
        : critical_section_(critical_section), nominal_period_us_(nominal_period_us)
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

        platform::IsrCriticalGuard guard(critical_section_);
        increment_saturating(sample_count_);

        bool period_overrun = false;
        bool execution_overrun = false;

        if (end_time_us < start_time_us) {
            increment_saturating(clock_error_count_);
            period_valid_ = false;
            last_period_us_ = 0U;
            last_execution_us_ = 0U;
            have_previous_start_ = false;
        } else {
            const std::uint64_t execution_us = end_time_us - start_time_us;
            if (execution_us > std::numeric_limits<std::uint32_t>::max()) {
                increment_saturating(clock_error_count_);
                last_execution_us_ = 0U;
            } else {
                last_execution_us_ = static_cast<std::uint32_t>(execution_us);
                update_max(max_execution_us_, last_execution_us_);
                execution_overrun = last_execution_us_ > nominal_period_us_;
            }

            if (have_previous_start_) {
                if (start_time_us < previous_start_us_) {
                    increment_saturating(clock_error_count_);
                    period_valid_ = false;
                    last_period_us_ = 0U;
                } else {
                    const std::uint64_t period_us = start_time_us - previous_start_us_;
                    if (period_us > std::numeric_limits<std::uint32_t>::max()) {
                        increment_saturating(clock_error_count_);
                        period_valid_ = false;
                        last_period_us_ = 0U;
                    } else {
                        last_period_us_ = static_cast<std::uint32_t>(period_us);
                        period_valid_ = true;
                        const std::uint32_t jitter = last_period_us_ > nominal_period_us_
                            ? last_period_us_ - nominal_period_us_
                            : nominal_period_us_ - last_period_us_;
                        update_max(max_jitter_us_, jitter);
                        period_overrun = last_period_us_ > nominal_period_us_;
                    }
                }
            } else {
                period_valid_ = false;
                last_period_us_ = 0U;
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
    }

    [[nodiscard]] RateControlTimingSnapshot snapshot() const noexcept
    {
        platform::IsrCriticalGuard guard(critical_section_);
        RateControlTimingSnapshot result{};
        result.nominal_period_us = nominal_period_us_;
        result.sample_count = sample_count_;
        result.last_period_us = last_period_us_;
        result.last_execution_us = last_execution_us_;
        result.max_jitter_us = max_jitter_us_;
        result.max_execution_us = max_execution_us_;
        result.overrun_count = overrun_count_;
        result.period_overrun_count = period_overrun_count_;
        result.execution_overrun_count = execution_overrun_count_;
        result.clock_error_count = clock_error_count_;
        result.period_valid = period_valid_;
        result.valid = valid();
        return result;
    }

private:
    static void increment_saturating(std::uint32_t& counter) noexcept
    {
        if (counter != std::numeric_limits<std::uint32_t>::max()) {
            ++counter;
        }
    }

    static void update_max(std::uint32_t& target, const std::uint32_t value) noexcept
    {
        if (value > target) {
            target = value;
        }
    }

    platform::IsrCriticalSection& critical_section_;
    const std::uint32_t nominal_period_us_{1000U};
    std::uint32_t sample_count_{0U};
    std::uint32_t last_period_us_{0U};
    std::uint32_t last_execution_us_{0U};
    std::uint32_t max_jitter_us_{0U};
    std::uint32_t max_execution_us_{0U};
    std::uint32_t overrun_count_{0U};
    std::uint32_t period_overrun_count_{0U};
    std::uint32_t execution_overrun_count_{0U};
    std::uint32_t clock_error_count_{0U};
    std::uint64_t previous_start_us_{0U};
    bool period_valid_{false};
    bool have_previous_start_{false};
};

} // namespace shahbaz::modules::mc_rate_control
