/**
 * @file WorkQueue.hpp
 * @brief Fixed-capacity cooperative scheduler and work item contracts.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::middleware::work_queue {

enum class WorkQueueStatus : std::uint8_t {
    Ok,
    Full,
    InvalidArgument,
    NotScheduled,
    WakeFailed
};

class WorkQueue;

/** @brief A non-owning item; its queue and clock context must outlive it. */
class WorkItem {
public:
    virtual ~WorkItem() { (void)ScheduleClear(); }
    virtual void Run() noexcept = 0;

    [[nodiscard]] WorkQueueStatus ScheduleNow() noexcept;
    /** @brief Queues this item under the injected ISR critical section; requires an ISR-capable runner. */
    [[nodiscard]] WorkQueueStatus ScheduleNowFromIsr() noexcept;
    [[nodiscard]] WorkQueueStatus ScheduleDelayed(platform::hrt_abstime delay_us) noexcept;
    [[nodiscard]] WorkQueueStatus ScheduleOnInterval(platform::hrt_abstime interval_us) noexcept;
    [[nodiscard]] WorkQueueStatus ScheduleClear() noexcept;

protected:
    WorkItem(
        WorkQueue& queue,
        platform::hrt_abstime (*clock_now)(void*) noexcept,
        void* context) noexcept
        : queue_(queue), clock_now_(clock_now), clock_context_(context)
    {
    }

private:
    friend class WorkQueue;

    WorkQueue& queue_;
    platform::hrt_abstime (*clock_now_)(void*) noexcept;
    void* clock_context_;
    platform::hrt_abstime interval_us_{0U};

    // These fields are accessed only while holding WorkQueue::mutex_.
    bool queued_{false};
    bool running_{false};
    bool cancel_after_run_{false};
    // ISR producer path; protected by the owning WorkQueue ISR critical section.
    bool isr_pending_{false};
};

/**
 * @brief Fixed-size deadline queue.
 *
 * One consumer may call run_one(); concurrent consumers are rejected. WorkItem
 * lifetime remains the owner's responsibility: an item must not be destroyed
 * while Run() is executing. Scheduling and cancellation may be called from
 * other task-context threads. Only ScheduleNowFromIsr() is ISR-safe; clear(),
 * destruction, and runner lifecycle changes require the interrupt source to be quiesced.
 */
class WorkQueue final {
public:
    static constexpr std::size_t kCapacity = 32U;
    static constexpr std::size_t kIsrCapacity = 8U;

    explicit WorkQueue(
        platform::Mutex& mutex,
        platform::IsrCriticalSection* isr_critical_section = nullptr) noexcept
        : mutex_(mutex), isr_critical_section_(isr_critical_section)
    {
    }

    /** @brief Enqueue a one-shot item at an absolute monotonic deadline. */
    [[nodiscard]] WorkQueueStatus schedule(
        WorkItem& item, platform::hrt_abstime due_us) noexcept
    {
        return schedule_impl(item, due_us, 0U);
    }

    /** @brief Attach the single task notification used by a WorkQueueRunner. */
    [[nodiscard]] WorkQueueStatus attach_wakeup(platform::TaskNotify& wakeup) noexcept
    {
        platform::LockGuard guard(mutex_);
        if (wakeup_ != nullptr) {
            return WorkQueueStatus::InvalidArgument;
        }
        wakeup_ = &wakeup;
        if (isr_critical_section_ != nullptr) {
            platform::IsrCriticalGuard isr_guard(*isr_critical_section_);
            isr_wakeup_ = &wakeup;
        }
        return WorkQueueStatus::Ok;
    }

    /** @brief Detach only the notification previously attached by its runner. */
    void detach_wakeup(platform::TaskNotify& wakeup) noexcept
    {
        platform::LockGuard guard(mutex_);
        if (wakeup_ == &wakeup) {
            if (isr_critical_section_ != nullptr) {
                platform::IsrCriticalGuard isr_guard(*isr_critical_section_);
                isr_wakeup_ = nullptr;
            }
            wakeup_ = nullptr;
        }
    }

    /** @brief Bounded ISR enqueue under the platform interrupt-safe critical section. */
    [[nodiscard]] WorkQueueStatus schedule_from_isr(WorkItem& item) noexcept
    {
        if (&item.queue_ != this) {
            return WorkQueueStatus::InvalidArgument;
        }
        if (isr_critical_section_ == nullptr) {
            return WorkQueueStatus::WakeFailed;
        }

        platform::TaskNotify* wakeup = nullptr;
        bool inserted = false;
        isr_critical_section_->enter_from_isr();
        wakeup = isr_wakeup_;
        if (wakeup == nullptr) {
            isr_critical_section_->exit_from_isr();
            return WorkQueueStatus::WakeFailed;
        }
        if (item.isr_pending_) {
            isr_critical_section_->exit_from_isr();
            return WorkQueueStatus::Ok;
        }

        for (WorkItem*& slot : isr_items_) {
            if (slot == nullptr) {
                slot = &item;
                item.isr_pending_ = true;
                inserted = true;
                break;
            }
        }
        if (!inserted) {
            isr_critical_section_->exit_from_isr();
            return WorkQueueStatus::Full;
        }
        isr_critical_section_->exit_from_isr();

        return wakeup->notify_from_isr() == platform::RtosStatus::Ok
            ? WorkQueueStatus::Ok
            : WorkQueueStatus::WakeFailed;
    }

    /** @brief Clear pending and queued work. Disable the item's ISR source before calling. */
    [[nodiscard]] WorkQueueStatus clear(WorkItem& item) noexcept
    {
        platform::LockGuard guard(mutex_);
        bool found = false;

        for (std::size_t i = 0U; i < items_.size(); ++i) {
            if (items_[i] == &item) {
                items_[i] = nullptr;
                due_[i] = 0U;
                item.queued_ = false;
                found = true;
                break;
            }
        }

        if (isr_critical_section_ != nullptr) {
            platform::IsrCriticalGuard isr_guard(*isr_critical_section_);
            for (WorkItem*& slot : isr_items_) {
                if (slot == &item) {
                    slot = nullptr;
                    item.isr_pending_ = false;
                    found = true;
                }
            }
        }

        if (item.running_) {
            item.cancel_after_run_ = true;
            found = true;
        }

        if (found) {
            item.interval_us_ = 0U;
            return WorkQueueStatus::Ok;
        }
        return WorkQueueStatus::NotScheduled;
    }

    /** @brief Execute at most one due item, outside the queue lock. */
    [[nodiscard]] bool run_one(platform::hrt_abstime now_us) noexcept
    {
        WorkItem* selected = nullptr;
        {
            platform::LockGuard guard(mutex_);
            if (consumer_active_) {
                return false;
            }

            if (isr_critical_section_ != nullptr) {
                platform::IsrCriticalGuard isr_guard(*isr_critical_section_);
                for (WorkItem*& slot : isr_items_) {
                    WorkItem* const pending = slot;
                    if (pending == nullptr) {
                        continue;
                    }
                    slot = nullptr;
                    pending->isr_pending_ = false;
                    selected = pending;
                    // An ISR wake supersedes a queued periodic fallback of the same item.
                    for (std::size_t i = 0U; i < kCapacity; ++i) {
                        if (items_[i] == selected) {
                            items_[i] = nullptr;
                            due_[i] = 0U;
                            selected->queued_ = false;
                            break;
                        }
                    }
                    break;
                }
            }

            std::size_t best = kCapacity;
            for (std::size_t i = 0U; selected == nullptr && i < kCapacity; ++i) {
                if (items_[i] != nullptr &&
                    due_[i] <= now_us &&
                    (best == kCapacity || due_[i] < due_[best])) {
                    best = i;
                }
            }

            if (selected == nullptr && best == kCapacity) {
                return false;
            }

            if (selected == nullptr) {
                selected = items_[best];
                items_[best] = nullptr;
                due_[best] = 0U;
                selected->queued_ = false;
            }
            selected->running_ = true;
            selected->cancel_after_run_ = false;
            consumer_active_ = true;
        }

        selected->Run();
        platform::hrt_abstime completed_at =
            selected->clock_now_ != nullptr
                ? selected->clock_now_(selected->clock_context_)
                : now_us;
        if (completed_at < now_us) {
            completed_at = now_us;
        }

        {
            platform::LockGuard guard(mutex_);
            selected->running_ = false;

            if (selected->cancel_after_run_) {
                selected->interval_us_ = 0U;
                selected->cancel_after_run_ = false;
            } else if (!selected->queued_ && selected->interval_us_ != 0U) {
                platform::hrt_abstime next_due = 0U;
                if (add_without_overflow(completed_at, selected->interval_us_, next_due)) {
                    // The running item occupies one capacity slot. schedule_impl()
                    // therefore leaves one array slot available for this recurrence.
                    for (std::size_t i = 0U; i < kCapacity; ++i) {
                        if (items_[i] == nullptr) {
                            items_[i] = selected;
                            due_[i] = next_due;
                            selected->queued_ = true;
                            break;
                        }
                    }
                } else {
                    selected->interval_us_ = 0U;
                }
            }

            consumer_active_ = false;
        }
        return true;
    }

    /** @brief Return the earliest queued absolute deadline, if one exists. */
    [[nodiscard]] bool next_due(platform::hrt_abstime& due_us) const noexcept
    {
        platform::LockGuard guard(mutex_);
        bool found = false;
        platform::hrt_abstime earliest = std::numeric_limits<platform::hrt_abstime>::max();
        for (std::size_t i = 0U; i < kCapacity; ++i) {
            if (items_[i] != nullptr && (!found || due_[i] < earliest)) {
                earliest = due_[i];
                found = true;
            }
        }
        if (found) {
            due_us = earliest;
        }
        return found;
    }

    /** @brief Timeout for TaskNotify::wait(), clamped to its uint32_t range. */
    [[nodiscard]] std::uint32_t wait_timeout_us(platform::hrt_abstime now_us) const noexcept
    {
        platform::hrt_abstime due = 0U;
        if (!next_due(due)) {
            return std::numeric_limits<std::uint32_t>::max();
        }
        if (due <= now_us) {
            return 0U;
        }
        const platform::hrt_abstime delta = due - now_us;
        const auto maximum = static_cast<platform::hrt_abstime>(
            std::numeric_limits<std::uint32_t>::max());
        return static_cast<std::uint32_t>(delta > maximum ? maximum : delta);
    }

    /** @brief Number of queued entries; an item currently in Run() is excluded. */
    [[nodiscard]] std::size_t size() const noexcept
    {
        platform::LockGuard guard(mutex_);
        std::size_t count = 0U;
        for (const WorkItem* item : items_) {
            count += item != nullptr ? 1U : 0U;
        }
        return count;
    }

private:
    friend class WorkItem;

    [[nodiscard]] static bool add_without_overflow(
        platform::hrt_abstime base,
        platform::hrt_abstime delta,
        platform::hrt_abstime& result) noexcept
    {
        const auto maximum = std::numeric_limits<platform::hrt_abstime>::max();
        if (delta > maximum - base) {
            return false;
        }
        result = base + delta;
        return true;
    }

    [[nodiscard]] WorkQueueStatus schedule_impl(
        WorkItem& item,
        platform::hrt_abstime due_us,
        platform::hrt_abstime interval_us) noexcept
    {
        platform::TaskNotify* wakeup = nullptr;
        {
            platform::LockGuard guard(mutex_);
            std::size_t slot = kCapacity;

            if (item.queued_) {
                for (std::size_t i = 0U; i < kCapacity; ++i) {
                    if (items_[i] == &item) {
                        slot = i;
                        break;
                    }
                }
                if (slot == kCapacity) {
                    return WorkQueueStatus::InvalidArgument;
                }
                // Coalesce duplicate schedules to the earliest deadline.
                if (due_us < due_[slot]) {
                    due_[slot] = due_us;
                }
            } else {
                std::size_t queued_count = 0U;
                for (const WorkItem* queued : items_) {
                    queued_count += queued != nullptr ? 1U : 0U;
                }
                const std::size_t active_count = consumer_active_ ? 1U : 0U;
                if (queued_count + active_count >= kCapacity) {
                    return WorkQueueStatus::Full;
                }
                for (std::size_t i = 0U; i < kCapacity; ++i) {
                    if (items_[i] == nullptr) {
                        slot = i;
                        break;
                    }
                }
                if (slot == kCapacity) {
                    return WorkQueueStatus::Full;
                }
                items_[slot] = &item;
                due_[slot] = due_us;
                item.queued_ = true;
            }

            item.interval_us_ = interval_us;
            item.cancel_after_run_ = false;
            wakeup = wakeup_;
        }

        if (wakeup != nullptr && wakeup->notify() != platform::RtosStatus::Ok) {
            return WorkQueueStatus::WakeFailed;
        }
        return WorkQueueStatus::Ok;
    }

    platform::Mutex& mutex_;
    platform::IsrCriticalSection* isr_critical_section_{nullptr};
    std::array<WorkItem*, kCapacity> items_{};
    std::array<platform::hrt_abstime, kCapacity> due_{};
    platform::TaskNotify* wakeup_{nullptr};
    // Access to the ISR-only queue and its wakeup pointer is serialized by
    // isr_critical_section_; no lock-free pointer atomics are assumed.
    platform::TaskNotify* isr_wakeup_{nullptr};
    std::array<WorkItem*, kIsrCapacity> isr_items_{};
    bool consumer_active_{false};
};

enum class WorkQueueId : std::uint8_t {
    I2c0,
    Estimator,
    RateControl,
    FlightControl,
    Comms,
    System
};

/** @brief Non-owning table for the six standard queues; registrations are startup-only. */
class WorkQueueManager final {
public:
    [[nodiscard]] WorkQueueStatus register_queue(WorkQueueId id, WorkQueue& queue) noexcept
    {
        const auto index = static_cast<std::size_t>(id);
        if (index >= queues_.size() || queues_[index] != nullptr) {
            return WorkQueueStatus::InvalidArgument;
        }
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
{
    if (clock_now_ == nullptr) {
        return WorkQueueStatus::InvalidArgument;
    }
    return queue_.schedule_impl(*this, clock_now_(clock_context_), 0U);
}

inline WorkQueueStatus WorkItem::ScheduleNowFromIsr() noexcept
{
    return queue_.schedule_from_isr(*this);
}

inline WorkQueueStatus WorkItem::ScheduleDelayed(platform::hrt_abstime delay_us) noexcept
{
    if (clock_now_ == nullptr) {
        return WorkQueueStatus::InvalidArgument;
    }
    const platform::hrt_abstime now = clock_now_(clock_context_);
    const auto maximum = std::numeric_limits<platform::hrt_abstime>::max();
    if (delay_us > maximum - now) {
        return WorkQueueStatus::InvalidArgument;
    }
    return queue_.schedule_impl(*this, now + delay_us, 0U);
}

inline WorkQueueStatus WorkItem::ScheduleOnInterval(platform::hrt_abstime interval_us) noexcept
{
    if (clock_now_ == nullptr || interval_us == 0U) {
        return WorkQueueStatus::InvalidArgument;
    }
    const platform::hrt_abstime now = clock_now_(clock_context_);
    const auto maximum = std::numeric_limits<platform::hrt_abstime>::max();
    if (interval_us > maximum - now) {
        return WorkQueueStatus::InvalidArgument;
    }
    return queue_.schedule_impl(*this, now + interval_us, interval_us);
}

inline WorkQueueStatus WorkItem::ScheduleClear() noexcept
{
    return queue_.clear(*this);
}

} // namespace shahbaz::middleware::work_queue
