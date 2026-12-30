/**
 * @file VehicleControlModeWorkItem.hpp
 * @brief Derives enabled controller loops from Commander and flight-task state.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/flight_mode_manager/FlightModeManagerModule.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::app {

/**
 * @brief Publishes the loop-enable contract used by Position/Attitude/Rate control.
 *
 * The flight-mode manager and this adapter execute on the same WorkQueue, so
 * reading its selected task is serialized with task transitions. Manual input
 * is enabled only with a fresh authenticated heartbeat; failsafe hold/landing
 * keep stabilization loops enabled without re-enabling pilot sticks.
 */
class VehicleControlModeWorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    VehicleControlModeWorkItem(
        middleware::work_queue::WorkQueue& queue,
        ClockNow clock_now,
        void* clock_context,
        modules::flight_mode_manager::FlightModeManagerModule& flight_modes,
        middleware::uorb::Topic<msg::VehicleStatus>& status_topic,
        middleware::uorb::Topic<msg::ActuatorArmed>& armed_topic,
        middleware::uorb::Topic<msg::TrajectorySetpoint>& trajectory_topic,
        middleware::uorb::Topic<msg::LinkStatus>& link_topic,
        middleware::uorb::Topic<msg::VehicleControlMode>& output_topic) noexcept
        : WorkItem(queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          flight_modes_(flight_modes),
          status_subscription_(status_topic),
          armed_subscription_(armed_topic),
          trajectory_subscription_(trajectory_topic),
          link_subscription_(link_topic),
          status_callback_(status_topic, *this),
          armed_callback_(armed_topic, *this),
          trajectory_callback_(trajectory_topic, *this),
          link_callback_(link_topic, *this),
          output_topic_(output_topic)
    {
    }

    VehicleControlModeWorkItem(const VehicleControlModeWorkItem&) = delete;
    VehicleControlModeWorkItem& operator=(const VehicleControlModeWorkItem&) = delete;

    ~VehicleControlModeWorkItem() override
    {
        active_.store(false, std::memory_order_release);
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr &&
            status_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            armed_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            trajectory_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            link_callback_.status() == middleware::uorb::TopicStatus::Ok;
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

        msg::VehicleStatus status{};
        if (status_subscription_.update(status)) status_sample_ = status;
        msg::ActuatorArmed armed{};
        if (armed_subscription_.update(armed)) armed_sample_ = armed;
        msg::TrajectorySetpoint trajectory{};
        if (trajectory_subscription_.update(trajectory)) trajectory_sample_ = trajectory;
        msg::LinkStatus link{};
        if (link_subscription_.update(link)) link_sample_ = link;

        const std::uint64_t now_us = clock_now_(clock_context_);
        const bool status_fresh = fresh(
            status_sample_.valid, status_sample_.timestamp,
            status_sample_.timestamp_sample, now_us, kStatusMaxAgeUs);
        const bool armed_fresh = fresh(
            armed_sample_.valid, armed_sample_.timestamp,
            armed_sample_.timestamp_sample, now_us, kStatusMaxAgeUs);
        const bool trajectory_fresh = fresh(
            trajectory_sample_.valid, trajectory_sample_.timestamp,
            trajectory_sample_.timestamp_sample, now_us, kTrajectoryMaxAgeUs);
        if (!status_fresh || !armed_fresh || !trajectory_fresh ||
            !armed_sample_.armed ||
            status_sample_.arming_state != msg::ArmingState::Armed) {
            publish_invalid(now_us);
            schedule_next();
            return;
        }

        const auto mode = flight_modes_.mode();
        if (status_sample_.failsafe &&
            status_sample_.nav_state != msg::NavState::CommsLostHold &&
            status_sample_.nav_state != msg::NavState::Landing) {
            // Critical/undefined failsafe states must never keep stale manual
            // control enabled. No motor or disarm action is performed here.
            publish_invalid(now_us);
            schedule_next();
            return;
        }

        msg::VehicleControlMode output{};
        output.timestamp = now_us;
        output.timestamp_sample = trajectory_sample_.timestamp_sample;
        output.valid = true;

        switch (mode) {
        case modules::flight_mode_manager::Mode::ManualAltitude:
            output.manual_enabled = link_healthy(now_us);
            output.attitude_enabled = true;
            output.rates_enabled = true;
            output.altitude_enabled = true;
            break;
        case modules::flight_mode_manager::Mode::Takeoff:
            output.attitude_enabled = true;
            output.rates_enabled = true;
            output.altitude_enabled = true;
            output.auto_takeoff_enabled = true;
            break;
        case modules::flight_mode_manager::Mode::Descend:
            output.attitude_enabled = true;
            output.rates_enabled = true;
            output.altitude_enabled = true;
            output.auto_land_enabled = true;
            break;
        case modules::flight_mode_manager::Mode::FailsafeHold:
            output.attitude_enabled = true;
            output.rates_enabled = true;
            output.altitude_enabled = true;
            break;
        case modules::flight_mode_manager::Mode::Inactive:
            output.valid = false;
            break;
        }

        if (output.valid) {
            (void)output_topic_.publish(output);
            last_update_valid_.store(true, std::memory_order_release);
        } else {
            publish_invalid(now_us);
        }
        schedule_next();
    }

private:
    [[nodiscard]] static bool fresh(
        const bool valid,
        const std::uint64_t timestamp,
        const std::uint64_t sample_time,
        const std::uint64_t now_us,
        const std::uint64_t max_age_us) noexcept
    {
        return valid && timestamp != 0U && sample_time != 0U &&
            timestamp <= now_us && sample_time <= now_us &&
            (now_us - timestamp) <= max_age_us &&
            (now_us - sample_time) <= max_age_us;
    }

    [[nodiscard]] bool link_healthy(const std::uint64_t now_us) const noexcept
    {
        return fresh(
            link_sample_.valid, link_sample_.timestamp,
            link_sample_.timestamp_sample, now_us, kLinkMaxAgeUs) &&
            link_sample_.connected && link_sample_.heartbeat_valid &&
            !link_sample_.awaiting_takeover &&
            link_sample_.active_client_id != 0U;
    }

    void publish_invalid(const std::uint64_t now_us) noexcept
    {
        msg::VehicleControlMode invalid{};
        invalid.timestamp = now_us;
        invalid.timestamp_sample = now_us;
        (void)output_topic_.publish(invalid);
        last_update_valid_.store(false, std::memory_order_release);
    }

    void schedule_next() noexcept
    {
        if (active_.load(std::memory_order_acquire)) {
            (void)ScheduleDelayed(kUpdateIntervalUs);
        }
    }

    static constexpr std::uint64_t kStatusMaxAgeUs = 100000U;
    static constexpr std::uint64_t kTrajectoryMaxAgeUs = 50000U;
    static constexpr std::uint64_t kLinkMaxAgeUs = 250000U;
    static constexpr std::uint64_t kUpdateIntervalUs = 10000U;

    ClockNow clock_now_{nullptr};
    void* clock_context_{nullptr};
    modules::flight_mode_manager::FlightModeManagerModule& flight_modes_;
    std::atomic<bool> active_{false};
    std::atomic<bool> last_update_valid_{false};

    middleware::uorb::Subscription<msg::VehicleStatus> status_subscription_;
    middleware::uorb::Subscription<msg::ActuatorArmed> armed_subscription_;
    middleware::uorb::Subscription<msg::TrajectorySetpoint> trajectory_subscription_;
    middleware::uorb::Subscription<msg::LinkStatus> link_subscription_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleStatus,
        middleware::work_queue::WorkItem> status_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ActuatorArmed,
        middleware::work_queue::WorkItem> armed_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::TrajectorySetpoint,
        middleware::work_queue::WorkItem> trajectory_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::LinkStatus,
        middleware::work_queue::WorkItem> link_callback_;

    middleware::uorb::Topic<msg::VehicleControlMode>& output_topic_;
    msg::VehicleStatus status_sample_{};
    msg::ActuatorArmed armed_sample_{};
    msg::TrajectorySetpoint trajectory_sample_{};
    msg::LinkStatus link_sample_{};
};

} // namespace shahbaz::app
