/**
 * @file EspWorkQueueRunner.hpp
 * @brief FreeRTOS task runner for the fixed-capacity WorkQueue.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "EspRtos.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::esp32s3 {

struct EspWorkQueueRunnerConfig final {
    const char* name{"wq"};
    std::uint32_t stack_size_bytes{4096U};
    std::uint32_t priority{10U};
    std::int8_t core_id{-1};
    std::uint32_t startup_timeout_us{1000000U};
};

class EspWorkQueueRunner final {
public:
    EspWorkQueueRunner(
        middleware::work_queue::WorkQueue& queue,
        EspRtos& rtos,
        const EspWorkQueueRunnerConfig& config) noexcept
        : queue_(queue), rtos_(rtos), config_(config)
    {
    }

    EspWorkQueueRunner(const EspWorkQueueRunner&) = delete;
    EspWorkQueueRunner& operator=(const EspWorkQueueRunner&) = delete;

    ~EspWorkQueueRunner()
    {
        if (task_handle_ != nullptr) {
            (void)stop(1000000U);
        }
    }

    [[nodiscard]] platform::RtosStatus start() noexcept
    {
        if (running_.load(std::memory_order_acquire) ||
            !ready_.valid() || !stopped_.valid()) {
            return platform::RtosStatus::InvalidArgument;
        }

        running_.store(true, std::memory_order_release);
        platform::TaskConfig task_config{
            config_.name,
            config_.stack_size_bytes,
            config_.priority,
            config_.core_id
        };
        const platform::RtosStatus created = rtos_.create_task(
            &task_entry, this, task_config, task_handle_);
        if (created != platform::RtosStatus::Ok) {
            running_.store(false, std::memory_order_release);
            task_handle_ = nullptr;
            return created;
        }

        const platform::RtosStatus ready = ready_.take(config_.startup_timeout_us);
        if (ready != platform::RtosStatus::Ok) {
            running_.store(false, std::memory_order_release);
            (void)wakeup_.notify();
            const auto stopped = stopped_.take(config_.startup_timeout_us);
            if (stopped == platform::RtosStatus::Ok) {
                task_handle_ = nullptr;
            }
            return ready;
        }
        return last_status_.load(std::memory_order_acquire);
    }

    [[nodiscard]] platform::RtosStatus stop(
        const std::uint32_t timeout_us = 1000000U) noexcept
    {
        if (task_handle_ == nullptr) {
            return platform::RtosStatus::Ok;
        }
        running_.store(false, std::memory_order_release);
        (void)wakeup_.notify();
        const platform::RtosStatus stopped = stopped_.take(timeout_us);
        if (stopped != platform::RtosStatus::Ok) {
            return stopped;
        }
        task_handle_ = nullptr;
        return platform::RtosStatus::Ok;
    }

    [[nodiscard]] bool running() const noexcept
    {
        return running_.load(std::memory_order_acquire);
    }

    [[nodiscard]] platform::RtosStatus last_status() const noexcept
    {
        return last_status_.load(std::memory_order_acquire);
    }

    [[nodiscard]] std::uint32_t stack_high_water_mark_bytes() const noexcept
    {
        if (!running_.load(std::memory_order_acquire)) {
            return stack_high_water_mark_bytes_.load(std::memory_order_acquire);
        }
        const auto task = static_cast<TaskHandle_t>(task_handle_);
        return task != nullptr
            ? static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task))
            : 0U;
    }

private:
    static void task_entry(void* context)
    {
        auto* const self = static_cast<EspWorkQueueRunner*>(context);
        self->wakeup_.set_target(xTaskGetCurrentTaskHandle());

        const auto attached = self->queue_.attach_wakeup(self->wakeup_);
        self->last_status_.store(
            attached == middleware::work_queue::WorkQueueStatus::Ok
                ? platform::RtosStatus::Ok
                : platform::RtosStatus::ResourceError,
            std::memory_order_release);
        if (attached != middleware::work_queue::WorkQueueStatus::Ok) {
            self->running_.store(false, std::memory_order_release);
        }
        (void)self->ready_.give();

        if (attached == middleware::work_queue::WorkQueueStatus::Ok) {
            while (self->running_.load(std::memory_order_acquire)) {
                while (self->running_.load(std::memory_order_acquire) &&
                       self->queue_.run_one(platform::hrt_absolute_time())) {
                }
                if (!self->running_.load(std::memory_order_acquire)) {
                    break;
                }
                std::uint32_t notifications = 0U;
                const auto wait_us =
                    self->queue_.wait_timeout_us(platform::hrt_absolute_time());
                const auto wait_status = self->wakeup_.wait(wait_us, notifications);
                if (wait_status != platform::RtosStatus::Ok &&
                    wait_status != platform::RtosStatus::Timeout) {
                    self->last_status_.store(wait_status, std::memory_order_release);
                    self->running_.store(false, std::memory_order_release);
                }
            }
            self->queue_.detach_wakeup(self->wakeup_);
        }

        self->wakeup_.clear_target();
        self->stack_high_water_mark_bytes_.store(
            static_cast<std::uint32_t>(
                uxTaskGetStackHighWaterMark(xTaskGetCurrentTaskHandle())),
            std::memory_order_release);
        (void)self->stopped_.give();
        vTaskDelete(nullptr);
    }

    middleware::work_queue::WorkQueue& queue_;
    EspRtos& rtos_;
    EspWorkQueueRunnerConfig config_;
    EspTaskNotify wakeup_{};
    EspBinarySemaphore ready_{};
    EspBinarySemaphore stopped_{};
    platform::TaskHandle task_handle_{nullptr};
    std::atomic<bool> running_{false};
    std::atomic<platform::RtosStatus> last_status_{platform::RtosStatus::Ok};
    std::atomic<std::uint32_t> stack_high_water_mark_bytes_{0U};
};

} // namespace shahbaz::esp32s3
