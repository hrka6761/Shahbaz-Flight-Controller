/**
 * @file StatusLedWorkItem.hpp
 * @brief Periodic, stale-safe consumer of the Commander LedControl topic.
 */
#pragma once

#include <cstdint>

#include "FlightTopics.hpp"
#include "shahbaz/drivers/lights/StatusLeds.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::app {

class StatusLedWorkItem final : public middleware::work_queue::WorkItem {
public:
    StatusLedWorkItem(
        middleware::work_queue::WorkQueue& queue,
        drivers::lights::StatusLeds& leds,
        middleware::uorb::Topic<msg::LedControl>& topic) noexcept
        : WorkItem(queue, &clock_now, nullptr),
          leds_(leds),
          topic_(topic),
          subscription_(topic_, *this)
    {
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        if (subscription_.status() != middleware::uorb::TopicStatus::Ok) {
            return middleware::work_queue::WorkQueueStatus::InvalidArgument;
        }
        return ScheduleNow();
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        return ScheduleClear();
    }

    void Run() noexcept override
    {
        const std::uint64_t now = platform::hrt_absolute_time();
        msg::LedControl control{};
        std::uint64_t generation = 0U;
        const auto copied = topic_.copy(control, generation);
        if (copied != middleware::uorb::TopicStatus::Ok ||
            !control.valid || control.timestamp == 0U ||
            now < control.timestamp || now - control.timestamp > kMaxAgeUs) {
            control = msg::LedControl{};
            control.timestamp = now;
            control.timestamp_sample = now;
            control.valid = true;
            control.green_on = false;
            control.red_blink = true;
        }
        (void)leds_.update(control, now);
        (void)ScheduleOnInterval(kUpdateIntervalUs);
    }

private:
    static platform::hrt_abstime clock_now(void*) noexcept
    {
        return platform::hrt_absolute_time();
    }

    static constexpr std::uint64_t kMaxAgeUs = 100000U;
    static constexpr std::uint64_t kUpdateIntervalUs = 50000U;

    drivers::lights::StatusLeds& leds_;
    middleware::uorb::Topic<msg::LedControl>& topic_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::LedControl, StatusLedWorkItem>
        subscription_;
};

} // namespace shahbaz::app
