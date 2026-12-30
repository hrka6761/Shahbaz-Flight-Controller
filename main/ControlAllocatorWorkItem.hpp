/**
 * @file ControlAllocatorWorkItem.hpp
 * @brief Disarmed-safe uORB adapter around the fixed-storage quad allocator.
 */
#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/control_allocation/Allocator.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/control_allocator/ControlAllocatorModule.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::app {

struct ControlAllocatorWorkItemConfig final {
    float motor_slew_per_s{10.0F};
    float nominal_dt_s{0.01F};
    std::uint64_t maximum_input_age_us{20000U};
    std::uint64_t maximum_update_gap_us{50000U};
    std::uint64_t update_interval_us{10000U};

    [[nodiscard]] bool valid() const noexcept
    {
        return std::isfinite(motor_slew_per_s) && motor_slew_per_s > 0.0F &&
            std::isfinite(nominal_dt_s) && nominal_dt_s > 0.0F &&
            maximum_input_age_us > 0U && maximum_update_gap_us > 0U &&
            update_interval_us > 0U;
    }
};

/**
 * @brief Allocates fresh torque/thrust only while Commander has armed the vehicle.
 *
 * This work item publishes ActuatorMotors as an internal command topic only.
 * It does not configure or write the physical PWM/ESC peripheral; that path
 * remains separately gated until the board, ESC calibration and HIL evidence
 * are approved.
 */
class ControlAllocatorWorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    ControlAllocatorWorkItem(
        middleware::work_queue::WorkQueue& queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::VehicleTorqueSetpoint>& torque_topic,
        middleware::uorb::Topic<msg::VehicleThrustSetpoint>& thrust_topic,
        middleware::uorb::Topic<msg::ActuatorArmed>& armed_topic,
        middleware::uorb::Topic<msg::ActuatorMotors>& motors_topic,
        middleware::uorb::Topic<msg::ControlAllocatorStatus>& status_topic,
        const ControlAllocatorWorkItemConfig& config = {}) noexcept
        : WorkItem(queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          torque_subscription_(torque_topic),
          thrust_subscription_(thrust_topic),
          armed_subscription_(armed_topic),
          torque_callback_(torque_topic, *this),
          thrust_callback_(thrust_topic, *this),
          armed_callback_(armed_topic, *this),
          motors_topic_(motors_topic),
          status_topic_(status_topic),
          config_(config),
          allocator_core_(allocator_, config.motor_slew_per_s,
                          config.maximum_input_age_us)
    {
    }

    ControlAllocatorWorkItem(const ControlAllocatorWorkItem&) = delete;
    ControlAllocatorWorkItem& operator=(const ControlAllocatorWorkItem&) = delete;

    ~ControlAllocatorWorkItem() override
    {
        active_.store(false, std::memory_order_release);
        allocator_core_.reset();
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr && config_.valid() &&
            allocator_.configured() &&
            torque_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            thrust_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            armed_callback_.status() == middleware::uorb::TopicStatus::Ok;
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
        allocator_core_.reset();
        const auto now_us = clock_now_ != nullptr ? clock_now_(clock_context_) : 0U;
        publish_invalid(now_us);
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

        msg::VehicleTorqueSetpoint torque{};
        if (torque_subscription_.update(torque)) torque_sample_ = torque;
        msg::VehicleThrustSetpoint thrust{};
        if (thrust_subscription_.update(thrust)) thrust_sample_ = thrust;
        msg::ActuatorArmed armed{};
        if (armed_subscription_.update(armed)) armed_sample_ = armed;

        const std::uint64_t now_us = clock_now_(clock_context_);
        const bool armed_fresh = fresh(
            armed_sample_.valid, armed_sample_.timestamp,
            armed_sample_.timestamp_sample, now_us, config_.maximum_input_age_us);

        // A fresh disarmed state is a known zero-output condition. A missing
        // or stale arm-state message is not interpreted as permission to run.
        if (armed_fresh && !armed_sample_.armed) {
            allocator_core_.reset();
            last_update_us_ = 0U;
            publish_disarmed(now_us);
            schedule_next();
            return;
        }

        const bool commands_fresh =
            fresh(torque_sample_.valid, torque_sample_.timestamp,
                  torque_sample_.timestamp_sample, now_us,
                  config_.maximum_input_age_us) &&
            fresh(thrust_sample_.valid, thrust_sample_.timestamp,
                  thrust_sample_.timestamp_sample, now_us,
                  config_.maximum_input_age_us);

        if (!armed_fresh || !armed_sample_.armed || !commands_fresh) {
            allocator_core_.reset();
            last_update_us_ = 0U;
            publish_invalid(now_us);
            schedule_next();
            return;
        }

        float dt_s = config_.nominal_dt_s;
        if (last_update_us_ != 0U) {
            if (now_us <= last_update_us_ ||
                (now_us - last_update_us_) > config_.maximum_update_gap_us) {
                allocator_core_.reset();
                last_update_us_ = 0U;
                publish_invalid(now_us);
                schedule_next();
                return;
            }
            dt_s = static_cast<float>(now_us - last_update_us_) * 1.0e-6F;
        }

        msg::ActuatorMotors motors{};
        msg::ControlAllocatorStatus status{};
        const bool updated = allocator_core_.update(
            torque_sample_, thrust_sample_, now_us, dt_s, motors, status);
        if (updated) {
            last_update_us_ = now_us;
            (void)motors_topic_.publish(motors);
            (void)status_topic_.publish(status);
            last_update_valid_.store(true, std::memory_order_release);
        } else {
            allocator_core_.reset();
            last_update_us_ = 0U;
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
        const std::uint64_t maximum_age_us) noexcept
    {
        return valid && timestamp != 0U && sample_time != 0U &&
            timestamp <= now_us && sample_time <= now_us &&
            (now_us - timestamp) <= maximum_age_us &&
            (now_us - sample_time) <= maximum_age_us;
    }

    void publish_disarmed(const std::uint64_t now_us) noexcept
    {
        msg::ActuatorMotors motors{};
        motors.timestamp = now_us;
        motors.timestamp_sample = now_us;
        (void)motors_topic_.publish(motors);

        msg::ControlAllocatorStatus status{};
        status.timestamp = now_us;
        status.timestamp_sample = now_us;
        status.limiting_scale = 1.0F;
        status.achieved_thrust = 0.0F;
        status.valid = true; // Known zero command because fresh arm state is disarmed.
        (void)status_topic_.publish(status);
        last_update_valid_.store(false, std::memory_order_release);
    }

    void publish_invalid(const std::uint64_t now_us) noexcept
    {
        msg::ActuatorMotors motors{};
        motors.timestamp = now_us;
        motors.timestamp_sample = now_us;
        (void)motors_topic_.publish(motors);

        msg::ControlAllocatorStatus status{};
        status.timestamp = now_us;
        status.timestamp_sample = now_us;
        (void)status_topic_.publish(status);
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
    std::atomic<bool> last_update_valid_{false};
    std::uint64_t last_update_us_{0U};

    middleware::uorb::Subscription<msg::VehicleTorqueSetpoint> torque_subscription_;
    middleware::uorb::Subscription<msg::VehicleThrustSetpoint> thrust_subscription_;
    middleware::uorb::Subscription<msg::ActuatorArmed> armed_subscription_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleTorqueSetpoint,
        middleware::work_queue::WorkItem> torque_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleThrustSetpoint,
        middleware::work_queue::WorkItem> thrust_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ActuatorArmed,
        middleware::work_queue::WorkItem> armed_callback_;

    middleware::uorb::Topic<msg::ActuatorMotors>& motors_topic_;
    middleware::uorb::Topic<msg::ControlAllocatorStatus>& status_topic_;
    ControlAllocatorWorkItemConfig config_{};
    control_allocation::QuadAllocator allocator_{};
    modules::control_allocator::ControlAllocatorModule allocator_core_;
    msg::VehicleTorqueSetpoint torque_sample_{};
    msg::VehicleThrustSetpoint thrust_sample_{};
    msg::ActuatorArmed armed_sample_{};
};

} // namespace shahbaz::app
