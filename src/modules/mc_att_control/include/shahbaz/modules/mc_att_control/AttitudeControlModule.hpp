/**
 * @file AttitudeControlModule.hpp
 * @brief Callback-driven uORB/WorkQueue adapter for quaternion attitude control.
 */
#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/mc_att_control/AttitudeControl.hpp"

namespace shahbaz::modules::mc_att_control {

struct AttitudeControlModuleConfig final {
    Config controller{};
    float nominal_dt_s{0.004F};
    float maximum_dt_s{0.02F};
    std::uint64_t maximum_sample_gap_us{20000U};
    std::uint64_t maximum_attitude_age_us{20000U};
    std::uint64_t maximum_setpoint_age_us{50000U};
    std::uint64_t maximum_arm_mode_age_us{250000U};
    std::uint64_t update_interval_us{4000U};

    [[nodiscard]] bool valid() const noexcept
    {
        return controller.valid() &&
               std::isfinite(nominal_dt_s) && nominal_dt_s > 0.0F &&
               std::isfinite(maximum_dt_s) &&
               maximum_dt_s >= nominal_dt_s &&
               maximum_dt_s <= controller.maximum_dt_s &&
               maximum_sample_gap_us > 0U &&
               maximum_attitude_age_us > 0U &&
               maximum_setpoint_age_us > 0U &&
               maximum_arm_mode_age_us > 0U &&
               update_interval_us > 0U;
    }
};

/**
 * @brief Runs the attitude controller in task context.
 *
 * Inputs are current EKF attitude, desired attitude, arming state and control
 * mode. Topic callbacks only schedule this WorkItem; a new attitude sample
 * advances the second-order reference model and controller once. Periodic
 * wakeups expire stale data even if all publishers stop.
 *
 * The output is a body-FRD angular-rate setpoint for the inner rate loop. This
 * module never owns torque, thrust, arming or disarming decisions.
 */
class AttitudeControlModule final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    AttitudeControlModule(
        middleware::work_queue::WorkQueue& attitude_queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::VehicleAttitude>& attitude_topic,
        middleware::uorb::Topic<msg::VehicleAttitudeSetpoint>& setpoint_topic,
        middleware::uorb::Topic<msg::ActuatorArmed>& armed_topic,
        middleware::uorb::Topic<msg::VehicleControlMode>& control_mode_topic,
        middleware::uorb::Topic<msg::VehicleRatesSetpoint>& rates_topic,
        const AttitudeControlModuleConfig& config = {}) noexcept
        : WorkItem(attitude_queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          attitude_subscription_(attitude_topic),
          setpoint_subscription_(setpoint_topic),
          armed_subscription_(armed_topic),
          control_mode_subscription_(control_mode_topic),
          attitude_callback_(attitude_topic, *this),
          setpoint_callback_(setpoint_topic, *this),
          armed_callback_(armed_topic, *this),
          control_mode_callback_(control_mode_topic, *this),
          rates_topic_(rates_topic),
          config_(config),
          controller_(config.controller)
    {
    }

    AttitudeControlModule(const AttitudeControlModule&) = delete;
    AttitudeControlModule& operator=(const AttitudeControlModule&) = delete;

    ~AttitudeControlModule() override
    {
        active_.store(false, std::memory_order_release);
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr && config_.valid() &&
               controller_.valid_config() &&
               attitude_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               setpoint_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               armed_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               control_mode_callback_.status() == middleware::uorb::TopicStatus::Ok;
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

    void Run() noexcept override
    {
        if (!active_.load(std::memory_order_acquire) || clock_now_ == nullptr) {
            return;
        }

        bool new_attitude = false;
        msg::VehicleAttitude next_attitude{};
        if (attitude_subscription_.update(next_attitude)) {
            attitude_sample_ = next_attitude;
            new_attitude = true;
        }

        msg::VehicleAttitudeSetpoint next_setpoint{};
        if (setpoint_subscription_.update(next_setpoint)) {
            setpoint_sample_ = next_setpoint;
        }
        msg::ActuatorArmed next_armed{};
        if (armed_subscription_.update(next_armed)) {
            armed_sample_ = next_armed;
        }
        msg::VehicleControlMode next_mode{};
        if (control_mode_subscription_.update(next_mode)) {
            control_mode_sample_ = next_mode;
        }

        const std::uint64_t now_us = clock_now_(clock_context_);
        if (reset_pending_.exchange(false, std::memory_order_acq_rel)) {
            controller_.reset();
            have_previous_attitude_sample_ = false;
        }

        const bool armed_fresh = fresh(
            armed_sample_.valid, armed_sample_.timestamp,
            armed_sample_.timestamp_sample, now_us,
            config_.maximum_arm_mode_age_us);
        const bool mode_fresh = fresh(
            control_mode_sample_.valid, control_mode_sample_.timestamp,
            control_mode_sample_.timestamp_sample, now_us,
            config_.maximum_arm_mode_age_us);
        const bool attitude_enabled =
            armed_fresh && armed_sample_.armed &&
            mode_fresh && control_mode_sample_.attitude_enabled;

        if (!attitude_enabled) {
            controller_.reset();
            have_previous_attitude_sample_ = false;
            last_update_valid_.store(false, std::memory_order_release);
            publish_invalid(now_us);
            schedule_next();
            return;
        }

        const bool inputs_fresh =
            fresh(attitude_sample_.valid, attitude_sample_.timestamp,
                  attitude_sample_.timestamp_sample, now_us,
                  config_.maximum_attitude_age_us) &&
            fresh(setpoint_sample_.valid, setpoint_sample_.timestamp,
                  setpoint_sample_.timestamp_sample, now_us,
                  config_.maximum_setpoint_age_us);

        if (!inputs_fresh) {
            controller_.reset();
            have_previous_attitude_sample_ = false;
            last_update_valid_.store(false, std::memory_order_release);
            publish_invalid(now_us);
            schedule_next();
            return;
        }

        if (new_attitude) {
            float dt_s = config_.nominal_dt_s;
            if (have_previous_attitude_sample_) {
                if (attitude_sample_.timestamp_sample <= previous_attitude_sample_us_) {
                    controller_.reset();
                    have_previous_attitude_sample_ = false;
                    last_update_valid_.store(false, std::memory_order_release);
                    publish_invalid(now_us);
                    schedule_next();
                    return;
                }
                const std::uint64_t delta_us =
                    attitude_sample_.timestamp_sample - previous_attitude_sample_us_;
                if (delta_us == 0U || delta_us > config_.maximum_sample_gap_us) {
                    controller_.reset();
                    have_previous_attitude_sample_ = false;
                    last_update_valid_.store(false, std::memory_order_release);
                    publish_invalid(now_us);
                    schedule_next();
                    return;
                }
                dt_s = static_cast<float>(delta_us) * 1.0e-6F;
            }

            msg::VehicleRatesSetpoint rates{};
            const bool valid = controller_.update(
                attitude_sample_, setpoint_sample_, dt_s, now_us, rates);
            last_update_valid_.store(valid, std::memory_order_release);
            if (valid) {
                (void)rates_topic_.publish(rates);
                previous_attitude_sample_us_ = attitude_sample_.timestamp_sample;
                have_previous_attitude_sample_ = true;
            } else {
                publish_invalid(now_us);
                // The attitude sample itself was consumed, even when its target
                // quaternion was rejected. Advance only the timing epoch; the
                // controller has preserved its last valid reference.
                previous_attitude_sample_us_ = attitude_sample_.timestamp_sample;
                have_previous_attitude_sample_ = true;
            }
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

    void publish_invalid(const std::uint64_t now_us) noexcept
    {
        msg::VehicleRatesSetpoint invalid{};
        invalid.timestamp = now_us;
        invalid.timestamp_sample = attitude_sample_.timestamp_sample;
        (void)rates_topic_.publish(invalid);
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

    middleware::uorb::Subscription<msg::VehicleAttitude> attitude_subscription_;
    middleware::uorb::Subscription<msg::VehicleAttitudeSetpoint> setpoint_subscription_;
    middleware::uorb::Subscription<msg::ActuatorArmed> armed_subscription_;
    middleware::uorb::Subscription<msg::VehicleControlMode> control_mode_subscription_;

    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleAttitude,
        middleware::work_queue::WorkItem> attitude_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleAttitudeSetpoint,
        middleware::work_queue::WorkItem> setpoint_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ActuatorArmed,
        middleware::work_queue::WorkItem> armed_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleControlMode,
        middleware::work_queue::WorkItem> control_mode_callback_;

    middleware::uorb::Topic<msg::VehicleRatesSetpoint>& rates_topic_;
    AttitudeControlModuleConfig config_{};
    AttitudeControl controller_{};
    msg::VehicleAttitude attitude_sample_{};
    msg::VehicleAttitudeSetpoint setpoint_sample_{};
    msg::ActuatorArmed armed_sample_{};
    msg::VehicleControlMode control_mode_sample_{};
    std::uint64_t previous_attitude_sample_us_{0U};
    bool have_previous_attitude_sample_{false};
};

} // namespace shahbaz::modules::mc_att_control
