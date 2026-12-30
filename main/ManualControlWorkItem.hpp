/**
 * @file ManualControlWorkItem.hpp
 * @brief Safe uORB/WorkQueue adapter for validated manual controller input.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/manual_control/ManualControl.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::app {

/**
 * @brief Converts authenticated owner input into a fresh ManualControlSetpoint.
 *
 * The adapter never caches a setpoint as an active command: every unsuccessful
 * processing epoch publishes an invalid setpoint. ManualControl owns replay,
 * link-freshness and conscious-takeover policy.
 */
class ManualControlWorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    ManualControlWorkItem(
        middleware::work_queue::WorkQueue& queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::ManualControlInput>& input_topic,
        middleware::uorb::Topic<msg::LinkStatus>& link_topic,
        middleware::uorb::Topic<msg::ManualControlSetpoint>& output_topic,
        const modules::manual_control::Config& config = {}) noexcept
        : WorkItem(queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          input_subscription_(input_topic),
          link_subscription_(link_topic),
          input_callback_(input_topic, *this),
          link_callback_(link_topic, *this),
          output_topic_(output_topic),
          controller_(config)
    {
    }

    ManualControlWorkItem(const ManualControlWorkItem&) = delete;
    ManualControlWorkItem& operator=(const ManualControlWorkItem&) = delete;

    ~ManualControlWorkItem() override
    {
        active_.store(false, std::memory_order_release);
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr &&
            input_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            link_callback_.status() == middleware::uorb::TopicStatus::Ok;
    }

    /** @brief Apply validated NVS parameters before this work item is started. */
    [[nodiscard]] bool configure(
        const modules::manual_control::Config& config) noexcept
    {
        if (active_.load(std::memory_order_acquire)) {
            return false;
        }
        return controller_.set_config(config);
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        if (!ready()) {
            return middleware::work_queue::WorkQueueStatus::InvalidArgument;
        }
        active_.store(true, std::memory_order_release);
        const auto status = ScheduleNow();
        if (status != middleware::work_queue::WorkQueueStatus::Ok) {
            active_.store(false, std::memory_order_release);
        }
        return status;
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        active_.store(false, std::memory_order_release);
        publish_invalid(clock_now_ != nullptr ? clock_now_(clock_context_) : 0U);
        return ScheduleClear();
    }

    [[nodiscard]] bool last_update_valid() const noexcept
    {
        return last_update_valid_.load(std::memory_order_acquire);
    }

    void Run() noexcept override
    {
        if (!active_.load(std::memory_order_acquire) || clock_now_ == nullptr) {
            return;
        }

        msg::ManualControlInput next_input{};
        if (input_subscription_.update(next_input)) {
            input_sample_ = next_input;
        }

        msg::LinkStatus next_link{};
        if (link_subscription_.update(next_link)) {
            link_sample_ = next_link;
        }

        const std::uint64_t now_us = clock_now_(clock_context_);
        msg::ManualControlSetpoint output{};
        const bool valid = now_us != 0U &&
            controller_.process(input_sample_, link_sample_, now_us, output);
        if (valid) {
            (void)output_topic_.publish(output);
            last_update_valid_.store(true, std::memory_order_release);
        } else {
            publish_invalid(now_us);
        }

        if (active_.load(std::memory_order_acquire)) {
            (void)ScheduleDelayed(kUpdateIntervalUs);
        }
    }

private:
    void publish_invalid(const std::uint64_t now_us) noexcept
    {
        msg::ManualControlSetpoint invalid{};
        invalid.timestamp = now_us;
        invalid.timestamp_sample = input_sample_.timestamp_sample;
        (void)output_topic_.publish(invalid);
        last_update_valid_.store(false, std::memory_order_release);
    }

    static constexpr std::uint64_t kUpdateIntervalUs = 20000U;

    ClockNow clock_now_{nullptr};
    void* clock_context_{nullptr};
    std::atomic<bool> active_{false};
    std::atomic<bool> last_update_valid_{false};

    middleware::uorb::Subscription<msg::ManualControlInput> input_subscription_;
    middleware::uorb::Subscription<msg::LinkStatus> link_subscription_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ManualControlInput,
        middleware::work_queue::WorkItem> input_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::LinkStatus,
        middleware::work_queue::WorkItem> link_callback_;

    middleware::uorb::Topic<msg::ManualControlSetpoint>& output_topic_;
    modules::manual_control::ManualControl controller_{};
    msg::ManualControlInput input_sample_{};
    msg::LinkStatus link_sample_{};
};

} // namespace shahbaz::app
