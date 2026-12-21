/** @file work_queue_test.cpp @brief Deterministic cooperative scheduling and lifecycle tests. */
#include <cstdint>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/ModuleBase.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"

namespace {

shahbaz::platform::hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<shahbaz::test::FakeClock*>(context)->now();
}

class Probe final : public shahbaz::middleware::work_queue::WorkItem {
public:
    Probe(shahbaz::middleware::work_queue::WorkQueue& queue, shahbaz::test::FakeClock& clock)
        : WorkItem(queue, &fake_now, &clock) {}
    void Run() noexcept override { ++runs; }
    std::uint32_t runs{0U};
};

class ModuleProbe final : public shahbaz::middleware::ModuleBase {
public:
    void print_status() const noexcept override {}
    bool fail_start{false};
    std::uint32_t stops{0U};
protected:
    shahbaz::middleware::ModuleStatus on_start() noexcept override
    { return fail_start ? shahbaz::middleware::ModuleStatus::StartFailed : shahbaz::middleware::ModuleStatus::Ok; }
    void on_stop() noexcept override { ++stops; }
};

} // namespace

TEST(WorkQueue, DelayedExecutionAndDuplicateScheduleAreDeterministic)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    shahbaz::middleware::work_queue::WorkQueue queue{mutex};
    Probe item{queue, clock};
    EXPECT_EQ(item.ScheduleDelayed(2500U), shahbaz::middleware::work_queue::WorkQueueStatus::Ok);
    EXPECT_EQ(item.ScheduleNow(), shahbaz::middleware::work_queue::WorkQueueStatus::Ok);
    EXPECT_EQ(queue.size(), 1U);
    EXPECT_TRUE(queue.run_one(clock.now()));
    EXPECT_EQ(item.runs, 1U);
    EXPECT_FALSE(queue.run_one(clock.now()));
}

TEST(WorkQueue, DelayedItemRunsAtItsDeadline)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    shahbaz::middleware::work_queue::WorkQueue queue{mutex};
    Probe item{queue, clock};
    EXPECT_EQ(item.ScheduleDelayed(2500U), shahbaz::middleware::work_queue::WorkQueueStatus::Ok);
    EXPECT_FALSE(queue.run_one(2499U));
    EXPECT_TRUE(queue.run_one(2500U));
    EXPECT_EQ(item.runs, 1U);
}

TEST(WorkQueue, IntervalRepeatsAndClearCancelsPendingWork)
{
    shahbaz::test::HostMutex mutex;
    shahbaz::test::FakeClock clock;
    shahbaz::middleware::work_queue::WorkQueue queue{mutex};
    Probe item{queue, clock};
    EXPECT_EQ(item.ScheduleOnInterval(2500U), shahbaz::middleware::work_queue::WorkQueueStatus::Ok);
    EXPECT_FALSE(queue.run_one(2499U));
    EXPECT_TRUE(queue.run_one(2500U));
    EXPECT_EQ(item.runs, 1U);
    EXPECT_EQ(queue.size(), 1U);
    EXPECT_EQ(item.ScheduleClear(), shahbaz::middleware::work_queue::WorkQueueStatus::Ok);
    EXPECT_FALSE(queue.run_one(5000U));
}

TEST(ModuleBase, EnforcesStartStopLifecycleAndPropagatesStartFailure)
{
    ModuleProbe module;
    EXPECT_EQ(module.start(), shahbaz::middleware::ModuleStatus::Ok);
    EXPECT_EQ(module.start(), shahbaz::middleware::ModuleStatus::InvalidState);
    EXPECT_EQ(module.stop(), shahbaz::middleware::ModuleStatus::Ok);
    EXPECT_EQ(module.stops, 1U);
    module.fail_start = true;
    EXPECT_EQ(module.start(), shahbaz::middleware::ModuleStatus::StartFailed);
    EXPECT_FALSE(module.running());
}
