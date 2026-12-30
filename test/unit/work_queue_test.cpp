/** @file work_queue_test.cpp @brief Deterministic scheduling, concurrency and lifecycle tests. */
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <thread>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/ModuleBase.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/middleware/work_queue/WorkQueueRunner.hpp"

namespace {

using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;

shahbaz::platform::hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<shahbaz::test::FakeClock*>(context)->now();
}

shahbaz::platform::hrt_abstime monotonic_now(void*) noexcept
{
    return shahbaz::platform::hrt_absolute_time();
}

class Probe final : public shahbaz::middleware::work_queue::WorkItem {
public:
    Probe(WorkQueue& queue, shahbaz::test::FakeClock& clock)
        : WorkItem(queue, &fake_now, &clock)
    {
    }

    void Run() noexcept override { ++runs; }
    std::uint32_t runs{0U};
};

class SelfClearingProbe final : public shahbaz::middleware::work_queue::WorkItem {
public:
    SelfClearingProbe(WorkQueue& queue, shahbaz::test::FakeClock& clock)
        : WorkItem(queue, &fake_now, &clock)
    {
    }

    void Run() noexcept override
    {
        ++runs;
        clear_status = ScheduleClear();
    }

    std::uint32_t runs{0U};
    WorkQueueStatus clear_status{WorkQueueStatus::NotScheduled};
};

class BlockingProbe final : public shahbaz::middleware::work_queue::WorkItem {
public:
    BlockingProbe(
        WorkQueue& queue,
        shahbaz::test::FakeClock& clock,
        std::mutex& mutex,
        std::condition_variable& condition)
        : WorkItem(queue, &fake_now, &clock), mutex_(mutex), condition_(condition)
    {
    }

    void Run() noexcept override
    {
        std::unique_lock<std::mutex> lock(mutex_);
        entered_ = true;
        condition_.notify_all();
        condition_.wait(lock, [this] { return released_; });
        ++runs;
    }

    [[nodiscard]] bool wait_until_entered(std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, timeout, [this] { return entered_; });
    }

    void release() noexcept
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            released_ = true;
        }
        condition_.notify_all();
    }

    std::uint32_t runs{0U};

private:
    std::mutex& mutex_;
    std::condition_variable& condition_;
    bool entered_{false};
    bool released_{false};
};

class RunnerProbe final : public shahbaz::middleware::work_queue::WorkItem {
public:
    RunnerProbe(WorkQueue& queue, std::atomic<std::uint32_t>& runs,
                std::mutex& mutex, std::condition_variable& condition)
        : WorkItem(queue, &monotonic_now, nullptr),
          runs_(runs), mutex_(mutex), condition_(condition)
    {
    }

    void Run() noexcept override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            runs_.fetch_add(1U, std::memory_order_release);
        }
        condition_.notify_all();
    }

private:
    std::atomic<std::uint32_t>& runs_;
    std::mutex& mutex_;
    std::condition_variable& condition_;
};

class OneShotFailNotify final : public shahbaz::platform::TaskNotify {
public:
    shahbaz::platform::RtosStatus notify() noexcept override
    {
        ++notifications;
        if (fail_next_) {
            fail_next_ = false;
            return shahbaz::platform::RtosStatus::ResourceError;
        }
        return shahbaz::platform::RtosStatus::Ok;
    }

    shahbaz::platform::RtosStatus wait(
        std::uint32_t timeout_us, std::uint32_t& value) noexcept override
    {
        (void)timeout_us;
        value = 0U;
        return shahbaz::platform::RtosStatus::Timeout;
    }

    std::uint32_t notifications{0U};

private:
    bool fail_next_{true};
};

class ModuleProbe final : public shahbaz::middleware::ModuleBase {
public:
    void print_status() const noexcept override {}
    bool fail_start{false};
    std::uint32_t starts{0U};
    std::uint32_t stops{0U};

protected:
    shahbaz::middleware::ModuleStatus on_start() noexcept override
    {
        ++starts;
        return fail_start
            ? shahbaz::middleware::ModuleStatus::StartFailed
            : shahbaz::middleware::ModuleStatus::Ok;
    }

    void on_stop() noexcept override { ++stops; }
};

} // namespace

TEST(WorkQueue, DelayedExecutionAndDuplicateScheduleAreDeterministic)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    Probe item{queue, clock};

    EXPECT_EQ(item.ScheduleDelayed(2500U), WorkQueueStatus::Ok);
    EXPECT_EQ(item.ScheduleNow(), WorkQueueStatus::Ok);
    EXPECT_EQ(queue.size(), 1U);
    EXPECT_TRUE(queue.run_one(clock.now()));
    EXPECT_EQ(item.runs, 1U);
    EXPECT_FALSE(queue.run_one(clock.now()));
}

TEST(WorkQueue, DelayedItemRunsAtItsDeadline)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    Probe item{queue, clock};
    shahbaz::platform::hrt_abstime deadline = 0U;

    EXPECT_EQ(item.ScheduleDelayed(2500U), WorkQueueStatus::Ok);
    EXPECT_TRUE(queue.next_due(deadline));
    EXPECT_EQ(deadline, 2500U);
    EXPECT_EQ(queue.wait_timeout_us(1000U), 1500U);
    EXPECT_FALSE(queue.run_one(2499U));
    EXPECT_TRUE(queue.run_one(2500U));
    EXPECT_EQ(item.runs, 1U);
}

TEST(WorkQueue, IntervalRepeatsAndClearCancelsPendingWork)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    Probe item{queue, clock};

    EXPECT_EQ(item.ScheduleOnInterval(2500U), WorkQueueStatus::Ok);
    EXPECT_FALSE(queue.run_one(2499U));
    EXPECT_TRUE(queue.run_one(2500U));
    EXPECT_EQ(item.runs, 1U);
    EXPECT_EQ(queue.size(), 1U);
    shahbaz::platform::hrt_abstime next_deadline = 0U;
    EXPECT_TRUE(queue.next_due(next_deadline));
    EXPECT_EQ(next_deadline, 5000U);
    EXPECT_EQ(item.ScheduleClear(), WorkQueueStatus::Ok);
    EXPECT_FALSE(queue.run_one(5000U));
}

TEST(WorkQueue, ItemCanCancelItsOwnPeriodicRepeatDuringRun)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    SelfClearingProbe item{queue, clock};

    EXPECT_EQ(item.ScheduleOnInterval(100U), WorkQueueStatus::Ok);
    EXPECT_TRUE(queue.run_one(100U));
    EXPECT_EQ(item.runs, 1U);
    EXPECT_EQ(item.clear_status, WorkQueueStatus::Ok);
    EXPECT_EQ(queue.size(), 0U);
    EXPECT_FALSE(queue.run_one(1000U));
}

TEST(WorkQueue, ClearDuringInFlightRunPreventsPeriodicReschedule)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    std::mutex gate_mutex;
    std::condition_variable gate_condition;
    BlockingProbe item{queue, clock, gate_mutex, gate_condition};

    EXPECT_EQ(item.ScheduleOnInterval(100U), WorkQueueStatus::Ok);
    std::thread consumer([&queue] { EXPECT_TRUE(queue.run_one(100U)); });

    EXPECT_TRUE(item.wait_until_entered(std::chrono::milliseconds(500)));
    EXPECT_EQ(item.ScheduleClear(), WorkQueueStatus::Ok);
    item.release();
    consumer.join();

    EXPECT_EQ(item.runs, 1U);
    EXPECT_EQ(queue.size(), 0U);
    EXPECT_FALSE(queue.run_one(1000U));
}

TEST(WorkQueue, RejectsConcurrentConsumerAndSerializesCallbacks)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    std::mutex gate_mutex;
    std::condition_variable gate_condition;
    BlockingProbe first{queue, clock, gate_mutex, gate_condition};
    Probe second{queue, clock};

    EXPECT_EQ(first.ScheduleNow(), WorkQueueStatus::Ok);
    EXPECT_EQ(second.ScheduleNow(), WorkQueueStatus::Ok);

    std::thread consumer([&queue] { EXPECT_TRUE(queue.run_one(0U)); });
    EXPECT_TRUE(first.wait_until_entered(std::chrono::milliseconds(500)));

    EXPECT_FALSE(queue.run_one(0U));
    first.release();
    consumer.join();

    EXPECT_EQ(first.runs, 1U);
    EXPECT_TRUE(queue.run_one(0U));
    EXPECT_EQ(second.runs, 1U);
}

TEST(WorkQueue, EnforcesFixedCapacityAndReusesClearedSlot)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    std::array<std::optional<Probe>, WorkQueue::kCapacity + 1U> items{};

    for (auto& item : items) {
        item.emplace(queue, clock);
    }
    for (std::size_t i = 0U; i < WorkQueue::kCapacity; ++i) {
        EXPECT_EQ(items[i]->ScheduleNow(), WorkQueueStatus::Ok);
    }

    EXPECT_EQ(queue.size(), WorkQueue::kCapacity);
    EXPECT_EQ(items.back()->ScheduleNow(), WorkQueueStatus::Full);
    EXPECT_EQ(items[0]->ScheduleClear(), WorkQueueStatus::Ok);
    EXPECT_EQ(items.back()->ScheduleNow(), WorkQueueStatus::Ok);
    EXPECT_EQ(queue.size(), WorkQueue::kCapacity);
}

TEST(WorkQueue, RejectsZeroIntervalAndDeadlineOverflow)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    Probe item{queue, clock};

    EXPECT_EQ(item.ScheduleOnInterval(0U), WorkQueueStatus::InvalidArgument);
    clock.advance_us(std::numeric_limits<shahbaz::platform::hrt_abstime>::max());
    EXPECT_EQ(item.ScheduleDelayed(1U), WorkQueueStatus::InvalidArgument);
    EXPECT_EQ(item.ScheduleOnInterval(1U), WorkQueueStatus::InvalidArgument);
}

TEST(WorkQueueManager, RegistersEachStandardQueueOnlyOnce)
{
    shahbaz::test::HostMutex mutex0;
    shahbaz::test::HostMutex mutex1;
    WorkQueue queue0{mutex0};
    WorkQueue queue1{mutex1};
    shahbaz::middleware::work_queue::WorkQueueManager manager;

    EXPECT_EQ(manager.register_queue(
        shahbaz::middleware::work_queue::WorkQueueId::I2c0, queue0), WorkQueueStatus::Ok);
    EXPECT_EQ(manager.register_queue(
        shahbaz::middleware::work_queue::WorkQueueId::I2c0, queue1), WorkQueueStatus::InvalidArgument);
    EXPECT_EQ(manager.register_queue(
        shahbaz::middleware::work_queue::WorkQueueId::System, queue1), WorkQueueStatus::Ok);
    EXPECT_EQ(manager.get(shahbaz::middleware::work_queue::WorkQueueId::I2c0), &queue0);
    EXPECT_EQ(manager.get(shahbaz::middleware::work_queue::WorkQueueId::System), &queue1);
    EXPECT_EQ(manager.get(static_cast<shahbaz::middleware::work_queue::WorkQueueId>(255U)), nullptr);
}

TEST(WorkQueue, WakeFailureKeepsEntryQueuedAndAllowsNotificationRetry)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex};
    OneShotFailNotify wakeup;
    Probe item{queue, clock};

    EXPECT_EQ(queue.attach_wakeup(wakeup), WorkQueueStatus::Ok);
    EXPECT_EQ(item.ScheduleNow(), WorkQueueStatus::WakeFailed);
    EXPECT_EQ(queue.size(), 1U);
    EXPECT_EQ(wakeup.notifications, 1U);

    EXPECT_EQ(item.ScheduleNow(), WorkQueueStatus::Ok);
    EXPECT_EQ(queue.size(), 1U);
    EXPECT_EQ(wakeup.notifications, 2U);
    EXPECT_TRUE(queue.run_one(clock.now()));
    EXPECT_EQ(item.runs, 1U);
}

TEST(WorkQueue, AllowsOnlyOneRunnerWakeupOwnerAtATime)
{
    shahbaz::test::HostMutex mutex;
    WorkQueue queue{mutex};
    shahbaz::test::HostTaskNotify first_wakeup;
    shahbaz::test::HostTaskNotify second_wakeup;

    EXPECT_EQ(queue.attach_wakeup(first_wakeup), WorkQueueStatus::Ok);
    EXPECT_EQ(queue.attach_wakeup(first_wakeup), WorkQueueStatus::InvalidArgument);
    EXPECT_EQ(queue.attach_wakeup(second_wakeup), WorkQueueStatus::InvalidArgument);

    queue.detach_wakeup(first_wakeup);
    EXPECT_EQ(queue.attach_wakeup(second_wakeup), WorkQueueStatus::Ok);
    queue.detach_wakeup(second_wakeup);
}

TEST(WorkQueueRunner, WakesForScheduledWorkAndStopsItsDedicatedTask)
{
    shahbaz::test::HostMutex mutex;
    WorkQueue queue{mutex};
    shahbaz::test::HostTaskNotify wakeup;
    shahbaz::test::HostBinarySemaphore stopped;
    shahbaz::middleware::work_queue::WorkQueueRunner runner{
        queue, wakeup, stopped, &monotonic_now, nullptr};
    shahbaz::test::HostRtos rtos;
    const shahbaz::platform::TaskConfig config{"wq-test", 4096U, 1U, -1};
    shahbaz::platform::TaskHandle handle = nullptr;
    std::atomic<std::uint32_t> runs{0U};
    std::mutex wait_mutex;
    std::condition_variable wait_condition;
    RunnerProbe item{queue, runs, wait_mutex, wait_condition};

    EXPECT_EQ(runner.start(rtos, config, handle), shahbaz::platform::RtosStatus::Ok);
    ASSERT_NE(handle, nullptr);

    std::thread task([&rtos, handle] {
        EXPECT_EQ(rtos.run(handle), shahbaz::platform::RtosStatus::Ok);
    });

    EXPECT_EQ(item.ScheduleDelayed(10000U), WorkQueueStatus::Ok);
    {
        std::unique_lock<std::mutex> lock(wait_mutex);
        EXPECT_TRUE(wait_condition.wait_for(
            lock, std::chrono::milliseconds(500),
            [&runs] { return runs.load(std::memory_order_acquire) == 1U; }));
    }

    EXPECT_EQ(item.ScheduleNow(), WorkQueueStatus::Ok);
    {
        std::unique_lock<std::mutex> lock(wait_mutex);
        EXPECT_TRUE(wait_condition.wait_for(
            lock, std::chrono::milliseconds(500),
            [&runs] { return runs.load(std::memory_order_acquire) == 2U; }));
    }

    EXPECT_EQ(runner.stop(500000U), shahbaz::platform::RtosStatus::Ok);
    task.join();
    EXPECT_FALSE(runner.running());
    EXPECT_EQ(runner.last_wait_status(), shahbaz::platform::RtosStatus::Ok);
}

TEST(ModuleBase, EnforcesLifecycleAndAllowsRetryAfterStartFailure)
{
    ModuleProbe module;

    EXPECT_EQ(module.start(), shahbaz::middleware::ModuleStatus::Ok);
    EXPECT_EQ(module.start(), shahbaz::middleware::ModuleStatus::InvalidState);
    EXPECT_EQ(module.starts, 1U);
    EXPECT_EQ(module.stop(), shahbaz::middleware::ModuleStatus::Ok);
    EXPECT_EQ(module.stop(), shahbaz::middleware::ModuleStatus::InvalidState);
    EXPECT_EQ(module.stops, 1U);

    module.fail_start = true;
    EXPECT_EQ(module.start(), shahbaz::middleware::ModuleStatus::StartFailed);
    EXPECT_FALSE(module.running());
    EXPECT_EQ(module.stops, 1U);

    module.fail_start = false;
    EXPECT_EQ(module.start(), shahbaz::middleware::ModuleStatus::Ok);
    EXPECT_EQ(module.stop(), shahbaz::middleware::ModuleStatus::Ok);
    EXPECT_EQ(module.starts, 3U);
    EXPECT_EQ(module.stops, 2U);
}


TEST(WorkQueue, IsrScheduleUsesCriticalSectionAndCoalescesRepeatedEvents)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::HostIsrCriticalSection isr_critical;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex, &isr_critical};
    shahbaz::test::HostTaskNotify wakeup;
    Probe item{queue, clock};

    EXPECT_EQ(item.ScheduleNowFromIsr(), WorkQueueStatus::WakeFailed);
    EXPECT_EQ(queue.attach_wakeup(wakeup), WorkQueueStatus::Ok);

    EXPECT_EQ(item.ScheduleNowFromIsr(), WorkQueueStatus::Ok);
    EXPECT_EQ(item.ScheduleNowFromIsr(), WorkQueueStatus::Ok);
    EXPECT_EQ(wakeup.isr_notification_count(), 1U);
    EXPECT_FALSE(mutex.is_locked());

    EXPECT_TRUE(queue.run_one(clock.now()));
    EXPECT_EQ(item.runs, 1U);
    EXPECT_FALSE(queue.run_one(clock.now()));
}

TEST(WorkQueue, ClearRemovesPendingIsrSchedule)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::HostIsrCriticalSection isr_critical;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex, &isr_critical};
    shahbaz::test::HostTaskNotify wakeup;
    Probe item{queue, clock};

    ASSERT_EQ(queue.attach_wakeup(wakeup), WorkQueueStatus::Ok);
    ASSERT_EQ(item.ScheduleNowFromIsr(), WorkQueueStatus::Ok);
    EXPECT_EQ(item.ScheduleClear(), WorkQueueStatus::Ok);
    EXPECT_FALSE(queue.run_one(clock.now()));
    EXPECT_EQ(item.runs, 0U);
}

TEST(WorkQueueRunner, WakesForIsrScheduledWork)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::HostIsrCriticalSection isr_critical;
    WorkQueue queue{mutex, &isr_critical};
    shahbaz::test::HostTaskNotify wakeup;
    shahbaz::test::HostBinarySemaphore stopped;
    shahbaz::middleware::work_queue::WorkQueueRunner runner{
        queue, wakeup, stopped, &monotonic_now, nullptr};
    shahbaz::test::HostRtos rtos;
    const shahbaz::platform::TaskConfig config{"wq-isr-test", 4096U, 2U, -1};
    shahbaz::platform::TaskHandle handle = nullptr;
    std::atomic<std::uint32_t> runs{0U};
    std::mutex wait_mutex;
    std::condition_variable wait_condition;
    RunnerProbe item{queue, runs, wait_mutex, wait_condition};

    ASSERT_EQ(runner.start(rtos, config, handle), shahbaz::platform::RtosStatus::Ok);
    std::thread task([&rtos, handle] {
        EXPECT_EQ(rtos.run(handle), shahbaz::platform::RtosStatus::Ok);
    });

    EXPECT_EQ(item.ScheduleNowFromIsr(), WorkQueueStatus::Ok);
    {
        std::unique_lock<std::mutex> lock(wait_mutex);
        EXPECT_TRUE(wait_condition.wait_for(
            lock, std::chrono::milliseconds(500),
            [&runs] { return runs.load(std::memory_order_acquire) == 1U; }));
    }

    EXPECT_EQ(wakeup.isr_notification_count(), 1U);
    EXPECT_EQ(runner.stop(500000U), shahbaz::platform::RtosStatus::Ok);
    task.join();
}


TEST(WorkQueue, IsrNotificationFailureLeavesWorkForPeriodicFallback)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::HostIsrCriticalSection isr_critical;
    shahbaz::test::FakeClock clock;
    WorkQueue queue{mutex, &isr_critical};
    OneShotFailNotify wakeup;
    Probe item{queue, clock};

    // The periodic deadline is already in place before the ISR notification fails.
    ASSERT_EQ(item.ScheduleOnInterval(1000U), WorkQueueStatus::Ok);
    ASSERT_EQ(queue.attach_wakeup(wakeup), WorkQueueStatus::Ok);
    EXPECT_EQ(item.ScheduleNowFromIsr(), WorkQueueStatus::WakeFailed);
    EXPECT_EQ(queue.size(), 1U);

    clock.advance_us(1000U);
    EXPECT_TRUE(queue.run_one(clock.now()));
    EXPECT_EQ(item.runs, 1U);
    EXPECT_EQ(queue.size(), 1U); // The fallback interval remains armed.
}
