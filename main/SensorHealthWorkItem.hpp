/**
 * @file SensorHealthWorkItem.hpp
 * @brief Periodic stale-sensor invalidation on the same queue as sensor ingress.
 */
#pragma once

#include <cstdint>

#include "SensorIngress.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::app {

class SensorHealthWorkItem final : public middleware::work_queue::WorkItem {
public:
    SensorHealthWorkItem(
        middleware::work_queue::WorkQueue& queue,
        SensorIngress& ingress) noexcept
        : WorkItem(queue, &clock_now, nullptr), ingress_(ingress)
    {
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        return ScheduleNow();
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        return ScheduleClear();
    }

    void Run() noexcept override
    {
        ingress_.poll(platform::hrt_absolute_time());
        (void)ScheduleOnInterval(kPollIntervalUs);
    }

private:
    static platform::hrt_abstime clock_now(void*) noexcept
    {
        return platform::hrt_absolute_time();
    }

    static constexpr std::uint64_t kPollIntervalUs = 50000U;
    SensorIngress& ingress_;
};

} // namespace shahbaz::app
