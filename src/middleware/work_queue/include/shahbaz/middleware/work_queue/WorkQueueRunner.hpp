/**
 * @file WorkQueueRunner.hpp
 * @brief One-task cooperative executor for a WorkQueue.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "shahbaz/middleware/work_queue/WorkQueue.hpp"

namespace shahbaz::middleware::work_queue {

/**
 * @brief Runs one WorkQueue from a dedicated platform task.
 *
 * The queue, runner, TaskNotify and stopped semaphore must outlive the task.
 * start()/stop() are lifecycle operations for one controlling task. stop()
 * must not be called from a WorkItem::Run() callback or an ISR.
 */
class WorkQueueRunner final {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    WorkQueueRunner(
        WorkQueue& queue,
        platform::TaskNotify& wakeup,
        platform::BinarySemaphore& stopped,
        ClockNow clock_now,
        void* clock_context) noexcept
        : queue_(queue),
          wakeup_(wakeup),
          stopped_(stopped),
          clock_now_(clock_now),
          clock_context_(clock_context)
    {
    }

    WorkQueueRunner(const WorkQueueRunner&) = delete;
    WorkQueueRunner& operator=(const WorkQueueRunner&) = delete;

    [[nodiscard]] platform::RtosStatus start(
        platform::Rtos& rtos,
        const platform::TaskConfig& config,
        platform::TaskHandle& handle) noexcept
    {
        handle = nullptr;
        if (started_ || clock_now_ == nullptr ||
            config.name == nullptr || config.name[0] == '\0' ||
            config.stack_size_bytes == 0U || config.core_id < -1) {
            return platform::RtosStatus::InvalidArgument;
        }

        const platform::RtosStatus drained = stopped_.take(0U);
        if (drained != platform::RtosStatus::Ok &&
            drained != platform::RtosStatus::Timeout) {
            return drained;
        }

        if (queue_.attach_wakeup(wakeup_) != WorkQueueStatus::Ok) {
            return platform::RtosStatus::ResourceError;
        }

        stop_requested_.store(false, std::memory_order_release);
        last_wait_status_.store(platform::RtosStatus::Ok, std::memory_order_release);

        platform::TaskHandle created = nullptr;
        const platform::RtosStatus result =
            rtos.create_task(&WorkQueueRunner::task_entry, this, config, created);
        if (result != platform::RtosStatus::Ok || created == nullptr) {
            queue_.detach_wakeup(wakeup_);
            return result == platform::RtosStatus::Ok
                ? platform::RtosStatus::ResourceError
                : result;
        }

        task_handle_ = created;
        started_ = true;
        handle = created;
        return platform::RtosStatus::Ok;
    }

    /** @brief Request task exit and wait up to timeout_us for its completion. */
    [[nodiscard]] platform::RtosStatus stop(std::uint32_t timeout_us) noexcept
    {
        if (!started_) {
            return platform::RtosStatus::InvalidArgument;
        }

        stop_requested_.store(true, std::memory_order_release);
        if (wakeup_.notify() != platform::RtosStatus::Ok) {
            return platform::RtosStatus::ResourceError;
        }

        const platform::RtosStatus result = stopped_.take(timeout_us);
        if (result != platform::RtosStatus::Ok) {
            return result;
        }

        queue_.detach_wakeup(wakeup_);
        task_handle_ = nullptr;
        started_ = false;
        return platform::RtosStatus::Ok;
    }

    [[nodiscard]] bool running() const noexcept
    {
        return running_.load(std::memory_order_acquire);
    }

    [[nodiscard]] platform::RtosStatus last_wait_status() const noexcept
    {
        return last_wait_status_.load(std::memory_order_acquire);
    }

private:
    static void task_entry(void* context) noexcept
    {
        if (context != nullptr) {
            static_cast<WorkQueueRunner*>(context)->execute();
        }
    }

    void execute() noexcept
    {
        running_.store(true, std::memory_order_release);

        while (!stop_requested_.load(std::memory_order_acquire)) {
            const platform::hrt_abstime now = clock_now_(clock_context_);
            if (queue_.run_one(now)) {
                continue;
            }

            const std::uint32_t timeout_us = queue_.wait_timeout_us(now);
            std::uint32_t notifications = 0U;
            const platform::RtosStatus result = wakeup_.wait(timeout_us, notifications);
            (void)notifications;

            if (result != platform::RtosStatus::Ok &&
                result != platform::RtosStatus::Timeout) {
                last_wait_status_.store(result, std::memory_order_release);
                break;
            }
        }

        running_.store(false, std::memory_order_release);
        (void)stopped_.give();
    }

    WorkQueue& queue_;
    platform::TaskNotify& wakeup_;
    platform::BinarySemaphore& stopped_;
    ClockNow clock_now_;
    void* clock_context_;
    platform::TaskHandle task_handle_{nullptr};
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> running_{false};
    std::atomic<platform::RtosStatus> last_wait_status_{platform::RtosStatus::Ok};
    bool started_{false};
};

} // namespace shahbaz::middleware::work_queue
