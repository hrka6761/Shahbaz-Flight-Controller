/**
 * @file PerfCounter.hpp
 * @brief Allocation-free execution count, elapsed-time and interval statistics.
 */

#pragma once

#include <cstdint>
#include <limits>

namespace shahbaz::system {

enum class PerfCounterMode : std::uint8_t { Count, Elapsed, Interval };

/** @brief Fixed-state performance statistics in microseconds; mean is accumulated in float. */
class PerfCounter final {
public:
    explicit constexpr PerfCounter(const PerfCounterMode mode = PerfCounterMode::Elapsed) noexcept : mode_(mode) {}

    void increment() noexcept
    {
        if (mode_ == PerfCounterMode::Count) {
            ++count_;
        }
    }
    void record_error() noexcept { ++error_count_; }

    /** @brief Records one elapsed duration. The argument is microseconds. */
    void record_elapsed(const std::uint64_t elapsed_us) noexcept
    {
        if (mode_ != PerfCounterMode::Elapsed) {
            return;
        }
        ++count_;
        add_sample(elapsed_us);
    }

    /** @brief Records an interval from monotonic timestamps; first call establishes the baseline. */
    [[nodiscard]] bool record_interval(const std::uint64_t timestamp_us) noexcept
    {
        if (mode_ != PerfCounterMode::Interval) {
            return false;
        }
        if (!has_timestamp_) {
            last_timestamp_us_ = timestamp_us;
            has_timestamp_ = true;
            ++count_;
            return false;
        }
        if (timestamp_us < last_timestamp_us_) {
            return false;
        }
        const std::uint64_t elapsed_us = timestamp_us - last_timestamp_us_;
        last_timestamp_us_ = timestamp_us;
        ++count_;
        add_sample(elapsed_us);
        return true;
    }

    void reset() noexcept
    {
        count_ = 0U;
        error_count_ = 0U;
        sample_count_ = 0U;
        min_elapsed_us_ = std::numeric_limits<std::uint64_t>::max();
        max_elapsed_us_ = 0U;
        mean_elapsed_us_ = 0.0F;
        last_timestamp_us_ = 0U;
        has_timestamp_ = false;
    }

    [[nodiscard]] constexpr PerfCounterMode mode() const noexcept { return mode_; }
    [[nodiscard]] constexpr std::uint64_t count() const noexcept { return count_; }
    [[nodiscard]] constexpr std::uint64_t error_count() const noexcept { return error_count_; }
    [[nodiscard]] constexpr std::uint64_t sample_count() const noexcept { return sample_count_; }
    [[nodiscard]] constexpr std::uint64_t min_elapsed_us() const noexcept
    {
        return sample_count_ == 0U ? 0U : min_elapsed_us_;
    }
    [[nodiscard]] constexpr std::uint64_t max_elapsed_us() const noexcept { return max_elapsed_us_; }
    [[nodiscard]] constexpr float mean_elapsed_us() const noexcept { return mean_elapsed_us_; }

private:
    void add_sample(const std::uint64_t elapsed_us) noexcept
    {
        if (elapsed_us < min_elapsed_us_) {
            min_elapsed_us_ = elapsed_us;
        }
        if (elapsed_us > max_elapsed_us_) {
            max_elapsed_us_ = elapsed_us;
        }
        ++sample_count_;
        const float sample = static_cast<float>(elapsed_us);
        mean_elapsed_us_ += (sample - mean_elapsed_us_) / static_cast<float>(sample_count_);
    }

    PerfCounterMode mode_;
    std::uint64_t count_{0U};
    std::uint64_t error_count_{0U};
    std::uint64_t sample_count_{0U};
    std::uint64_t min_elapsed_us_{std::numeric_limits<std::uint64_t>::max()};
    std::uint64_t max_elapsed_us_{0U};
    float mean_elapsed_us_{0.0F};
    std::uint64_t last_timestamp_us_{0U};
    bool has_timestamp_{false};
};

} // namespace shahbaz::system
