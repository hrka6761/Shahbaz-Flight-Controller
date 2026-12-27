/**
 * @file WorkQueue.hpp
 * @brief Fixed-capacity cooperative scheduler and work item contracts.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::middleware::work_queue {

enum class WorkQueueStatus : std::uint8_t { Ok, Full, InvalidArgument, NotScheduled };
class WorkQueue;

/** @brief Base item; Run must be short and cooperative because one queue runs serially. */
class WorkItem {
public:
    virtual ~WorkItem() { (void)ScheduleClear(); }
    virtual void Run() noexcept = 0;
    [[nodiscard]] WorkQueueStatus ScheduleNow() noexcept;
    [[nodiscard]] WorkQueueStatus ScheduleDelayed(platform::hrt_abstime delay_us) noexcept;
    [[nodiscard]] WorkQueueStatus ScheduleOnInterval(platform::hrt_abstime interval_us) noexcept;
    [[nodiscard]] WorkQueueStatus ScheduleClear() noexcept;
protected:
    WorkItem(WorkQueue& queue, platform::hrt_abstime (*clock_now)(void*) noexcept, void* context) noexcept
        : queue_(queue), clock_now_(clock_now), clock_context_(context) {}
private:
    friend class WorkQueue;
    WorkQueue& queue_;
    platform::hrt_abstime (*clock_now_)(void*) noexcept;
    void* clock_context_;
    platform::hrt_abstime interval_us_{0U};
    bool queued_{false};
};

/** @brief Fixed-size deadline queue. Call run_one() from one dedicated RTOS task. */
class WorkQueue final {
public:
    static constexpr std::size_t kCapacity = 32U;
    explicit WorkQueue(platform::Mutex& mutex) noexcept : mutex_(mutex) {}
    [[nodiscard]] WorkQueueStatus schedule(WorkItem& item, platform::hrt_abstime due_us) noexcept
    {
        platform::LockGuard guard(mutex_);
        if (item.queued_) {
            for (std::size_t i = 0U; i < items_.size(); ++i) {
                if (items_[i] == &item) {
                    if (due_us < due_[i]) due_[i] = due_us;
                    return WorkQueueStatus::Ok;
                }
            }
        }
        for (std::size_t i = 0U; i < items_.size(); ++i) {
            if (items_[i] == nullptr) {
                items_[i] = &item; due_[i] = due_us; item.queued_ = true;
                return WorkQueueStatus::Ok;
            }
        }
        return WorkQueueStatus::Full;
    }
    [[nodiscard]] WorkQueueStatus clear(WorkItem& item) noexcept
    {
        platform::LockGuard guard(mutex_);
        for (WorkItem*& queued : items_) {
            if (queued == &item) { queued = nullptr; item.queued_ = false; item.interval_us_ = 0U; return WorkQueueStatus::Ok; }
        }
        return WorkQueueStatus::NotScheduled;
    }
    /** @brief Runs at most one due item outside the queue lock. */
    [[nodiscard]] bool run_one(platform::hrt_abstime now_us) noexcept
    {
        WorkItem* selected = nullptr;
        {
            platform::LockGuard guard(mutex_);
            std::size_t best = kCapacity;
            for (std::size_t i = 0U; i < kCapacity; ++i) {
                if (items_[i] != nullptr && due_[i] <= now_us && (best == kCapacity || due_[i] < due_[best])) best = i;
            }
            if (best == kCapacity) return false;
            selected = items_[best]; items_[best] = nullptr; selected->queued_ = false;
        }
        selected->Run();
        if (selected->interval_us_ != 0U) (void)schedule(*selected, now_us + selected->interval_us_);
        return true;
    }
    [[nodiscard]] std::size_t size() const noexcept
    {
        platform::LockGuard guard(mutex_); std::size_t count = 0U;
        for (const WorkItem* item : items_) count += item != nullptr ? 1U : 0U;
        return count;
    }
private:
    platform::Mutex& mutex_;
    std::array<WorkItem*, kCapacity> items_{};
    std::array<platform::hrt_abstime, kCapacity> due_{};
};

enum class WorkQueueId : std::uint8_t { I2c0, Estimator, RateControl, FlightControl, Comms, System };

/** @brief Non-owning table for the six standard queues; registrations are startup-only. */
class WorkQueueManager final {
public:
    [[nodiscard]] WorkQueueStatus register_queue(WorkQueueId id, WorkQueue& queue) noexcept
    {
        const auto index = static_cast<std::size_t>(id);
        if (index >= queues_.size()) return WorkQueueStatus::InvalidArgument;
        if (queues_[index] != nullptr) return WorkQueueStatus::InvalidArgument;
        queues_[index] = &queue;
        return WorkQueueStatus::Ok;
    }
    [[nodiscard]] WorkQueue* get(WorkQueueId id) const noexcept
    {
        const auto index = static_cast<std::size_t>(id);
        return index < queues_.size() ? queues_[index] : nullptr;
    }
private:
    std::array<WorkQueue*, 6U> queues_{};
};

inline WorkQueueStatus WorkItem::ScheduleNow() noexcept
{ interval_us_ = 0U; return queue_.schedule(*this, clock_now_(clock_context_)); }
inline WorkQueueStatus WorkItem::ScheduleDelayed(platform::hrt_abstime delay_us) noexcept
{ interval_us_ = 0U; return queue_.schedule(*this, clock_now_(clock_context_) + delay_us); }
inline WorkQueueStatus WorkItem::ScheduleOnInterval(platform::hrt_abstime interval_us) noexcept
{ interval_us_ = interval_us; return queue_.schedule(*this, clock_now_(clock_context_) + interval_us); }
inline WorkQueueStatus WorkItem::ScheduleClear() noexcept { return queue_.clear(*this); }

} // namespace shahbaz::middleware::work_queue
