/**
 * @file RuntimeMetrics.hpp
 * @brief Fixed-storage FreeRTOS runtime and per-core idle measurements.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace shahbaz::app {

struct CpuLoadSample final {
    bool valid{false};
    std::uint32_t core0_busy_percent{0U};
    std::uint32_t core1_busy_percent{0U};
    std::uint64_t interval_us{0U};
};

/**
 * @brief Samples fixed-capacity FreeRTOS task state without dynamic allocation.
 *
 * Per-core load is derived from the runtime counters of IDLE0 and IDLE1.
 * This reports total CPU busy time per core; it does not identify which
 * unpinned task consumed the time or prove a control-loop-specific budget.
 */
class RuntimeMetrics final {
public:
    RuntimeMetrics() = default;
    RuntimeMetrics(const RuntimeMetrics&) = delete;
    RuntimeMetrics& operator=(const RuntimeMetrics&) = delete;

    [[nodiscard]] bool capture(CpuLoadSample& sample) noexcept
    {
        sample = CpuLoadSample{};
        const UBaseType_t task_count = uxTaskGetNumberOfTasks();
        if (task_count == 0U || task_count > kMaximumTasks) {
            return false;
        }

        configRUN_TIME_COUNTER_TYPE total_runtime = 0U;
        task_count_ = uxTaskGetSystemState(
            tasks_.data(), kMaximumTasks, &total_runtime);
        if (task_count_ == 0U || total_runtime == 0U) {
            return false;
        }

        std::uint64_t idle0 = 0U;
        std::uint64_t idle1 = 0U;
        bool found_idle0 = false;
        bool found_idle1 = false;
        for (UBaseType_t i = 0U; i < task_count_; ++i) {
            const TaskStatus_t& task = tasks_[i];
            if (task.pcTaskName == nullptr) {
                continue;
            }
            if (std::strcmp(task.pcTaskName, "IDLE0") == 0) {
                idle0 = static_cast<std::uint64_t>(task.ulRunTimeCounter);
                found_idle0 = true;
            } else if (std::strcmp(task.pcTaskName, "IDLE1") == 0) {
                idle1 = static_cast<std::uint64_t>(task.ulRunTimeCounter);
                found_idle1 = true;
            }
        }
        if (!found_idle0 || !found_idle1) {
            have_baseline_ = false;
            return false;
        }

        const std::uint64_t now_us =
            static_cast<std::uint64_t>(esp_timer_get_time());
        if (!have_baseline_ || now_us <= previous_sample_us_ ||
            idle0 < previous_idle0_us_ || idle1 < previous_idle1_us_) {
            update_baseline(now_us, idle0, idle1);
            return true;
        }

        const std::uint64_t elapsed_us = now_us - previous_sample_us_;
        if (elapsed_us == 0U) {
            update_baseline(now_us, idle0, idle1);
            return true;
        }

        sample.core0_busy_percent = busy_percent(
            elapsed_us, idle0 - previous_idle0_us_);
        sample.core1_busy_percent = busy_percent(
            elapsed_us, idle1 - previous_idle1_us_);
        sample.interval_us = elapsed_us;
        sample.valid = true;

        update_baseline(now_us, idle0, idle1);
        return true;
    }

    [[nodiscard]] UBaseType_t task_count() const noexcept
    {
        return task_count_;
    }

    [[nodiscard]] const TaskStatus_t& task(const UBaseType_t index) const noexcept
    {
        return tasks_[index < task_count_ ? index : 0U];
    }

private:
    static constexpr UBaseType_t kMaximumTasks = 48U;

    [[nodiscard]] static std::uint32_t busy_percent(
        const std::uint64_t elapsed_us,
        const std::uint64_t idle_us) noexcept
    {
        if (elapsed_us == 0U || idle_us >= elapsed_us) {
            return 0U;
        }
        const std::uint64_t busy_us = elapsed_us - idle_us;
        const std::uint64_t percent = (busy_us * 100U) / elapsed_us;
        return static_cast<std::uint32_t>(percent > 100U ? 100U : percent);
    }

    void update_baseline(
        const std::uint64_t now_us,
        const std::uint64_t idle0,
        const std::uint64_t idle1) noexcept
    {
        previous_sample_us_ = now_us;
        previous_idle0_us_ = idle0;
        previous_idle1_us_ = idle1;
        have_baseline_ = true;
    }

    std::array<TaskStatus_t, kMaximumTasks> tasks_{};
    UBaseType_t task_count_{0U};
    std::uint64_t previous_sample_us_{0U};
    std::uint64_t previous_idle0_us_{0U};
    std::uint64_t previous_idle1_us_{0U};
    bool have_baseline_{false};
};

} // namespace shahbaz::app
