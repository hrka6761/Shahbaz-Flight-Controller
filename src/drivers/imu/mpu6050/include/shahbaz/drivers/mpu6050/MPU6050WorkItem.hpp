/**
 * @file MPU6050WorkItem.hpp
 * @brief WorkQueue adapter for interrupt-driven and periodic MPU6050 reads.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/drivers/mpu6050/MPU6050.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::drivers::mpu6050 {

/**
 * @brief Reads MPU6050 in the i2c0 task and forwards complete valid samples.
 *
 * The DRDY callback only schedules this work item through the ISR-safe queue
 * path. A 1 ms periodic deadline is retained as a fallback if an interrupt is
 * missed. The callback executes in WorkQueue task context and may publish the
 * supplied messages to uORB; it must remain bounded and nonblocking.
 *
 * Shutdown order: stop the WorkQueueRunner, call MPU6050::deinit(), then call
 * stop() and destroy this item. This prevents a concurrent ISR or Run() from
 * retaining a pointer to the item.
 */
class MPU6050WorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;
    using SampleCallback = void (*)(
        void* context,
        const msg::SensorAccel& accel,
        const msg::SensorGyro& gyro,
        float temperature_c) noexcept;

    static constexpr platform::hrt_abstime kFallbackIntervalUs = 1000U;

    MPU6050WorkItem(
        middleware::work_queue::WorkQueue& queue,
        MPU6050& imu,
        ClockNow clock_now,
        void* clock_context,
        SampleCallback callback = nullptr,
        void* callback_context = nullptr) noexcept
        : WorkItem(queue, clock_now, clock_context),
          imu_(imu),
          clock_now_(clock_now),
          clock_context_(clock_context),
          callback_(callback),
          callback_context_(callback_context)
    {
    }

    MPU6050WorkItem(const MPU6050WorkItem&) = delete;
    MPU6050WorkItem& operator=(const MPU6050WorkItem&) = delete;

    /** @brief Bind DRDY and schedule the 1 ms missed-interrupt fallback. */
    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        using middleware::work_queue::WorkQueueStatus;
        if (started_.load(std::memory_order_acquire) ||
            !imu_.initialized() || clock_now_ == nullptr) {
            return WorkQueueStatus::InvalidArgument;
        }

        imu_.set_data_ready_work_item(this);
        started_.store(true, std::memory_order_release);
        const WorkQueueStatus status = ScheduleOnInterval(kFallbackIntervalUs);
        if (status != WorkQueueStatus::Ok) {
            (void)ScheduleClear();
            started_.store(false, std::memory_order_release);
            imu_.set_data_ready_work_item(nullptr);
            return status;
        }

        // Preserve a DRDY event latched between device init and worker start.
        if (imu_.data_ready()) {
            const WorkQueueStatus immediate = ScheduleNow();
            if (immediate != WorkQueueStatus::Ok) {
                (void)ScheduleClear();
                started_.store(false, std::memory_order_release);
                imu_.set_data_ready_work_item(nullptr);
                return immediate;
            }
        }
        return WorkQueueStatus::Ok;
    }

    /**
     * @brief Detach scheduling and cancel pending work.
     *
     * The owner must first stop the queue runner and deinitialize the sensor.
     */
    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        using middleware::work_queue::WorkQueueStatus;
        if (!started_.exchange(false, std::memory_order_acq_rel)) {
            return WorkQueueStatus::NotScheduled;
        }
        imu_.set_data_ready_work_item(nullptr);
        const WorkQueueStatus status = ScheduleClear();
        return status == WorkQueueStatus::NotScheduled ? WorkQueueStatus::Ok : status;
    }

    void Run() noexcept override
    {
        if (!started_.load(std::memory_order_acquire)) {
            return;
        }

        msg::SensorAccel accel{};
        msg::SensorGyro gyro{};
        float temperature_c = 0.0F;
        const platform::hrt_abstime sample_time_us = clock_now_(clock_context_);
        const Status status =
            imu_.read_sample(accel, gyro, temperature_c, sample_time_us);
        last_status_.store(status, std::memory_order_release);
        if (status != Status::Ok) {
            return;
        }

        last_sample_time_us_.store(sample_time_us, std::memory_order_release);
        successful_samples_.fetch_add(1U, std::memory_order_relaxed);
        if (callback_ != nullptr) {
            callback_(callback_context_, accel, gyro, temperature_c);
        }
    }

    [[nodiscard]] Status last_status() const noexcept
    {
        return last_status_.load(std::memory_order_acquire);
    }

    [[nodiscard]] std::uint64_t last_sample_time_us() const noexcept
    {
        return last_sample_time_us_.load(std::memory_order_acquire);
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
    MPU6050& imu_;
    ClockNow clock_now_;
    void* clock_context_;
    SampleCallback callback_;
    void* callback_context_;
    std::atomic<bool> started_{false};
    std::atomic<Status> last_status_{Status::NotInitialized};
    std::atomic<std::uint64_t> last_sample_time_us_{0U};
    std::atomic<std::uint32_t> successful_samples_{0U};
};

} // namespace shahbaz::drivers::mpu6050
