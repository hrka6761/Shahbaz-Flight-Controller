/**
 * @file FlightModeManagerModule.hpp
 * @brief Callback-driven uORB/WorkQueue adapter for flight-task selection.
 */
#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/flight_mode_manager/FlightModeManager.hpp"

namespace shahbaz::modules::flight_mode_manager {

struct FlightModeManagerModuleConfig final {
    Config manager{};
    std::uint64_t manual_max_age_us{250000U};
    std::uint64_t position_max_age_us{100000U};
    std::uint64_t attitude_max_age_us{100000U};
    std::uint64_t land_max_age_us{250000U};
    std::uint64_t link_max_age_us{500000U};
    std::uint64_t status_max_age_us{250000U};
    std::uint64_t command_max_age_us{250000U};
    std::uint64_t update_interval_us{20000U};

    [[nodiscard]] bool valid() const noexcept
    {
        return manager.valid() &&
               manual_max_age_us > 0U &&
               position_max_age_us > 0U &&
               attitude_max_age_us > 0U &&
               land_max_age_us > 0U &&
               link_max_age_us > 0U &&
               status_max_age_us > 0U &&
               command_max_age_us > 0U &&
               update_interval_us > 0U;
    }
};

/**
 * @brief Executes FlightModeManager in the FlightControl task context.
 *
 * Commander remains the authority for arming and the 3 s/5 min link failsafe
 * timers. This module maps Commander nav_state to ManualAltitude,
 * FailsafeHold or Descend, and accepts only fresh, authenticated manual and
 * command topics. The output is a TrajectorySetpoint; no actuator topic is
 * written here.
 *
 * Topic callbacks only schedule this WorkItem. A periodic wake enforces source
 * freshness even if publishers stop. The owner must keep topics, queue and
 * clock alive for this object's lifetime.
 */
class FlightModeManagerModule final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    FlightModeManagerModule(
        middleware::work_queue::WorkQueue& flight_control_queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::ManualControlSetpoint>& manual_topic,
        middleware::uorb::Topic<msg::VehicleLocalPosition>& position_topic,
        middleware::uorb::Topic<msg::VehicleAttitude>& attitude_topic,
        middleware::uorb::Topic<msg::VehicleLandDetected>& land_topic,
        middleware::uorb::Topic<msg::LinkStatus>& link_topic,
        middleware::uorb::Topic<msg::VehicleStatus>& status_topic,
        middleware::uorb::Topic<msg::VehicleCommand>& command_topic,
        middleware::uorb::Topic<msg::TrajectorySetpoint>& trajectory_topic,
        const FlightModeManagerModuleConfig& config) noexcept
        : WorkItem(flight_control_queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          manual_subscription_(manual_topic),
          position_subscription_(position_topic),
          attitude_subscription_(attitude_topic),
          land_subscription_(land_topic),
          link_subscription_(link_topic),
          status_subscription_(status_topic),
          command_subscription_(command_topic),
          manual_callback_(manual_topic, *this),
          position_callback_(position_topic, *this),
          attitude_callback_(attitude_topic, *this),
          land_callback_(land_topic, *this),
          link_callback_(link_topic, *this),
          status_callback_(status_topic, *this),
          command_callback_(command_topic, *this),
          trajectory_topic_(trajectory_topic),
          config_(config),
          manager_(config.manager)
    {
    }

    FlightModeManagerModule(const FlightModeManagerModule&) = delete;
    FlightModeManagerModule& operator=(const FlightModeManagerModule&) = delete;

    ~FlightModeManagerModule() override
    {
        active_.store(false, std::memory_order_release);
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr && config_.valid() &&
               manager_.valid_config() &&
               manual_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               position_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               attitude_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               land_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               link_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               status_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               command_callback_.status() == middleware::uorb::TopicStatus::Ok;
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        if (!ready()) {
            return middleware::work_queue::WorkQueueStatus::InvalidArgument;
        }
        reset_pending_.store(true, std::memory_order_release);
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
        reset_pending_.store(true, std::memory_order_release);
        last_update_valid_.store(false, std::memory_order_release);
        return ScheduleClear();
    }

    [[nodiscard]] bool last_update_valid() const noexcept
    {
        return last_update_valid_.load(std::memory_order_acquire);
    }

    [[nodiscard]] Mode mode() const noexcept { return manager_.mode(); }
    [[nodiscard]] bool landing_complete() const noexcept
    {
        return manager_.landing_complete();
    }

    void Run() noexcept override
    {
        if (!active_.load(std::memory_order_acquire) || clock_now_ == nullptr) {
            return;
        }

        msg::ManualControlSetpoint manual{};
        if (manual_subscription_.update(manual)) {
            manual_sample_ = manual;
        }
        msg::VehicleLocalPosition position{};
        if (position_subscription_.update(position)) {
            position_sample_ = position;
        }
        msg::VehicleAttitude attitude{};
        if (attitude_subscription_.update(attitude)) {
            attitude_sample_ = attitude;
        }
        msg::VehicleLandDetected land{};
        if (land_subscription_.update(land)) {
            land_sample_ = land;
        }
        msg::LinkStatus link{};
        if (link_subscription_.update(link)) {
            link_sample_ = link;
        }
        msg::VehicleStatus status{};
        if (status_subscription_.update(status)) {
            status_sample_ = status;
        }
        msg::VehicleCommand command{};
        if (command_subscription_.update(command)) {
            command_sample_ = command;
        }

        const std::uint64_t now_us = clock_now_(clock_context_);
        if (reset_pending_.exchange(false, std::memory_order_acq_rel)) {
            manager_.reset();
        }

        Input input{};
        input.manual = manual_sample_;
        input.position = position_sample_;
        input.land = land_sample_;
        input.link = link_sample_;
        input.status = status_sample_;
        input.command = command_sample_;
        input.now_us = now_us;

        input.position_fresh = fresh(
            position_sample_.valid && position_sample_.z_valid &&
                position_sample_.vz_valid &&
                std::isfinite(position_sample_.z_m) &&
                std::isfinite(position_sample_.vz_m_s),
            position_sample_.timestamp, position_sample_.timestamp_sample,
            now_us, config_.position_max_age_us);

        input.manual_fresh = fresh(
            manual_sample_.valid &&
                std::isfinite(manual_sample_.roll) &&
                std::isfinite(manual_sample_.pitch) &&
                std::isfinite(manual_sample_.yaw) &&
                std::isfinite(manual_sample_.throttle) &&
                manual_sample_.roll >= -1.0F && manual_sample_.roll <= 1.0F &&
                manual_sample_.pitch >= -1.0F && manual_sample_.pitch <= 1.0F &&
                manual_sample_.yaw >= -1.0F && manual_sample_.yaw <= 1.0F &&
                manual_sample_.throttle >= 0.0F && manual_sample_.throttle <= 1.0F,
            manual_sample_.timestamp, manual_sample_.timestamp_sample,
            now_us, config_.manual_max_age_us);

        input.land_fresh = fresh(
            land_sample_.valid, land_sample_.timestamp,
            land_sample_.timestamp_sample, now_us, config_.land_max_age_us);

        input.link_fresh = fresh(
            link_sample_.valid, link_sample_.timestamp,
            link_sample_.timestamp_sample, now_us, config_.link_max_age_us);

        input.status_fresh = fresh(
            status_sample_.valid, status_sample_.timestamp,
            status_sample_.timestamp_sample, now_us, config_.status_max_age_us);

        input.command_fresh = fresh(
            command_sample_.valid, command_sample_.timestamp,
            command_sample_.timestamp_sample, now_us, config_.command_max_age_us);

        input.yaw_rad = yaw_from_attitude(attitude_sample_, now_us);

        msg::TrajectorySetpoint trajectory{};
        if (input.status_fresh && input.position_fresh &&
            std::isfinite(input.yaw_rad)) {
            trajectory = manager_.update(input);
        } else {
            manager_.reset();
        }

        if (trajectory.valid) {
            (void)trajectory_topic_.publish(trajectory);
            last_update_valid_.store(true, std::memory_order_release);
        } else {
            publish_invalid(now_us);
        }

        schedule_next();
    }

private:
    [[nodiscard]] static bool fresh(
        const bool valid,
        const std::uint64_t timestamp_us,
        const std::uint64_t sample_time_us,
        const std::uint64_t now_us,
        const std::uint64_t maximum_age_us) noexcept
    {
        return valid && now_us >= sample_time_us &&
               now_us - sample_time_us <= maximum_age_us &&
               (timestamp_us == 0U || now_us >= timestamp_us);
    }

    [[nodiscard]] float yaw_from_attitude(
        const msg::VehicleAttitude& attitude,
        const std::uint64_t now_us) const noexcept
    {
        if (!fresh(attitude.valid, attitude.timestamp,
                   attitude.timestamp_sample, now_us,
                   config_.attitude_max_age_us)) {
            return msg::kInvalidFloat;
        }
        const float w = attitude.q[0U];
        const float x = attitude.q[1U];
        const float y = attitude.q[2U];
        const float z = attitude.q[3U];
        if (!std::isfinite(w) || !std::isfinite(x) ||
            !std::isfinite(y) || !std::isfinite(z)) {
            return msg::kInvalidFloat;
        }
        const float norm = std::sqrt(w * w + x * x + y * y + z * z);
        if (!std::isfinite(norm) || norm <= 1.0e-6F) {
            return msg::kInvalidFloat;
        }
        const float qw = w / norm;
        const float qx = x / norm;
        const float qy = y / norm;
        const float qz = z / norm;
        const float yaw = std::atan2(
            2.0F * (qw * qz + qx * qy),
            1.0F - 2.0F * (qy * qy + qz * qz));
        return std::isfinite(yaw) ? yaw : msg::kInvalidFloat;
    }

    void publish_invalid(const std::uint64_t now_us) noexcept
    {
        msg::TrajectorySetpoint invalid{};
        invalid.timestamp = now_us;
        invalid.timestamp_sample = position_sample_.timestamp_sample;
        (void)trajectory_topic_.publish(invalid);
        last_update_valid_.store(false, std::memory_order_release);
    }

    void schedule_next() noexcept
    {
        if (active_.load(std::memory_order_acquire)) {
            (void)ScheduleDelayed(config_.update_interval_us);
        }
    }

    ClockNow clock_now_{nullptr};
    void* clock_context_{nullptr};
    std::atomic<bool> active_{false};
    std::atomic<bool> reset_pending_{false};
    std::atomic<bool> last_update_valid_{false};

    middleware::uorb::Subscription<msg::ManualControlSetpoint> manual_subscription_;
    middleware::uorb::Subscription<msg::VehicleLocalPosition> position_subscription_;
    middleware::uorb::Subscription<msg::VehicleAttitude> attitude_subscription_;
    middleware::uorb::Subscription<msg::VehicleLandDetected> land_subscription_;
    middleware::uorb::Subscription<msg::LinkStatus> link_subscription_;
    middleware::uorb::Subscription<msg::VehicleStatus> status_subscription_;
    middleware::uorb::Subscription<msg::VehicleCommand> command_subscription_;

    middleware::uorb::SubscriptionCallbackWorkItem<msg::ManualControlSetpoint,
        middleware::work_queue::WorkItem> manual_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLocalPosition,
        middleware::work_queue::WorkItem> position_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleAttitude,
        middleware::work_queue::WorkItem> attitude_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLandDetected,
        middleware::work_queue::WorkItem> land_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::LinkStatus,
        middleware::work_queue::WorkItem> link_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleStatus,
        middleware::work_queue::WorkItem> status_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleCommand,
        middleware::work_queue::WorkItem> command_callback_;

    middleware::uorb::Topic<msg::TrajectorySetpoint>& trajectory_topic_;
    FlightModeManagerModuleConfig config_{};
    FlightModeManager manager_{};

    msg::ManualControlSetpoint manual_sample_{};
    msg::VehicleLocalPosition position_sample_{};
    msg::VehicleAttitude attitude_sample_{};
    msg::VehicleLandDetected land_sample_{};
    msg::LinkStatus link_sample_{};
    msg::VehicleStatus status_sample_{};
    msg::VehicleCommand command_sample_{};
};

} // namespace shahbaz::modules::flight_mode_manager
