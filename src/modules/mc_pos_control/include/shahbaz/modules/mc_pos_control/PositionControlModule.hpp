/**
 * @file PositionControlModule.hpp
 * @brief Callback-driven uORB/WorkQueue adapter for vertical position control.
 */
#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/mc_pos_control/PositionControl.hpp"
#include "shahbaz/modules/mc_pos_control/TakeoffHandling.hpp"

namespace shahbaz::modules::mc_pos_control {

struct PositionControlModuleConfig final {
    Config controller{};
    TakeoffConfig takeoff{};
    std::uint64_t maximum_trajectory_age_us{50000U};
    std::uint64_t maximum_land_age_us{250000U};
    std::uint64_t maximum_arm_mode_age_us{250000U};
    std::uint64_t maximum_allocator_age_us{50000U};
    std::uint64_t maximum_failsafe_flags_age_us{50000U};
    std::uint64_t maximum_control_dt_us{50000U};
    std::uint64_t update_interval_us{10000U};
    float nominal_dt_s{0.01F};
    float takeoff_speed_threshold_m_s{0.1F};
    float takeoff_altitude_threshold_m{0.15F};

    [[nodiscard]] bool valid() const noexcept
    {
        return controller.valid() && takeoff.valid() &&
            maximum_trajectory_age_us > 0U && maximum_land_age_us > 0U &&
            maximum_arm_mode_age_us > 0U && maximum_allocator_age_us > 0U &&
            maximum_failsafe_flags_age_us > 0U &&
            maximum_control_dt_us > 0U && update_interval_us > 0U &&
            std::isfinite(nominal_dt_s) && nominal_dt_s > 0.0F &&
            std::isfinite(takeoff_speed_threshold_m_s) &&
            takeoff_speed_threshold_m_s >= 0.0F &&
            std::isfinite(takeoff_altitude_threshold_m) &&
            takeoff_altitude_threshold_m >= 0.0F;
    }
};

class PositionControlModule final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    PositionControlModule(
        middleware::work_queue::WorkQueue& queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::VehicleLocalPosition>& position_topic,
        middleware::uorb::Topic<msg::TrajectorySetpoint>& trajectory_topic,
        middleware::uorb::Topic<msg::ActuatorArmed>& armed_topic,
        middleware::uorb::Topic<msg::VehicleLandDetected>& land_topic,
        middleware::uorb::Topic<msg::VehicleControlMode>& mode_topic,
        middleware::uorb::Topic<msg::ControlAllocatorStatus>& allocation_topic,
        middleware::uorb::Topic<msg::FailsafeFlags>& failsafe_flags_topic,
        middleware::uorb::Topic<msg::VehicleAttitudeSetpoint>& attitude_output,
        middleware::uorb::Topic<msg::VehicleThrustSetpoint>& thrust_output,
        const PositionControlModuleConfig& config = {}) noexcept
        : WorkItem(queue, clock_now, clock_context),
          clock_now_(clock_now), clock_context_(clock_context),
          position_subscription_(position_topic),
          trajectory_subscription_(trajectory_topic),
          armed_subscription_(armed_topic),
          land_subscription_(land_topic),
          mode_subscription_(mode_topic),
          allocation_subscription_(allocation_topic),
          failsafe_flags_subscription_(failsafe_flags_topic),
          position_callback_(position_topic, *this),
          trajectory_callback_(trajectory_topic, *this),
          armed_callback_(armed_topic, *this),
          land_callback_(land_topic, *this),
          mode_callback_(mode_topic, *this),
          allocation_callback_(allocation_topic, *this),
          failsafe_flags_callback_(failsafe_flags_topic, *this),
          attitude_output_(attitude_output), thrust_output_(thrust_output),
          config_(config), controller_(config.controller), takeoff_(config.takeoff)
    {
    }

    PositionControlModule(const PositionControlModule&) = delete;
    PositionControlModule& operator=(const PositionControlModule&) = delete;
    ~PositionControlModule() override
    {
        active_.store(false, std::memory_order_release);
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr && config_.valid() &&
            controller_.valid_config() && takeoff_.valid_config() &&
            position_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            trajectory_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            armed_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            land_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            mode_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            allocation_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            failsafe_flags_callback_.status() == middleware::uorb::TopicStatus::Ok;
    }

    /**
     * @brief Apply Commander-owned FailsafeFlags to the vertical control demand.
     *
     * A barometer failure commands the documented NED-down descent setpoint
     * only while ToF is unavailable. Once the Commander confirms a fresh,
     * in-range ToF reading, the normal FlightModeManager descend trajectory is
     * retained and its EKF HAGL feedback must remain valid. Undefined altitude
     * sensor combinations or control-path faults never fall through to Manual.
     */
    [[nodiscard]] static bool apply_failsafe_override(
        const msg::FailsafeFlags& flags,
        const msg::VehicleLocalPosition& position,
        float& z_setpoint_m,
        float& vertical_speed_setpoint_m_s) noexcept
    {
        if (!flags.valid || flags.control_failure ||
            flags.reason == msg::FailsafeReason::ImuFailure ||
            flags.reason == msg::FailsafeReason::BarometerAndTofFailure) {
            return false;
        }

        if (flags.emergency_descent) {
            if (flags.reason != msg::FailsafeReason::BarometerFailure ||
                flags.tof_final_land ||
                !std::isfinite(flags.vertical_speed_setpoint_m_s) ||
                flags.vertical_speed_setpoint_m_s <= 0.0F ||
                flags.vertical_speed_setpoint_m_s > 1.0F) {
                return false;
            }
            z_setpoint_m = msg::kInvalidFloat;
            vertical_speed_setpoint_m_s = flags.vertical_speed_setpoint_m_s;
            return true;
        }

        if (flags.tof_final_land) {
            if (flags.reason != msg::FailsafeReason::BarometerFailure ||
                !std::isfinite(flags.tof_distance_m) ||
                flags.tof_distance_m < 0.03F ||
                flags.tof_distance_m > 2.0F ||
                !position.hagl_valid ||
                !std::isfinite(position.hagl_m) ||
                position.hagl_m < 0.0F ||
                position.hagl_m > 2.0F) {
                return false;
            }
            return true;
        }

        // Barometer failure must be represented by one of the two explicit
        // phases. An incomplete/contradictory flag set must not use a stale
        // FlightModeManager trajectory.
        if (flags.reason == msg::FailsafeReason::BarometerFailure) {
            return false;
        }
        return true;
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        if (!ready()) return middleware::work_queue::WorkQueueStatus::InvalidArgument;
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
        if (!active_.load(std::memory_order_acquire) || clock_now_ == nullptr) return;

        bool new_position = false;
        msg::VehicleLocalPosition p{};
        if (position_subscription_.update(p)) {
            position_sample_ = p;
            new_position = true;
        }
        msg::TrajectorySetpoint t{};
        if (trajectory_subscription_.update(t)) trajectory_sample_ = t;
        msg::ActuatorArmed a{};
        if (armed_subscription_.update(a)) armed_sample_ = a;
        msg::VehicleLandDetected l{};
        if (land_subscription_.update(l)) land_sample_ = l;
        msg::VehicleControlMode m{};
        if (mode_subscription_.update(m)) mode_sample_ = m;
        msg::ControlAllocatorStatus alloc{};
        if (allocation_subscription_.update(alloc)) allocation_sample_ = alloc;
        msg::FailsafeFlags failsafe_flags{};
        if (failsafe_flags_subscription_.update(failsafe_flags)) {
            failsafe_flags_sample_ = failsafe_flags;
        }

        const std::uint64_t now = clock_now_(clock_context_);
        if (reset_pending_.exchange(false, std::memory_order_acq_rel)) reset();

        const bool armed_fresh = fresh(
            armed_sample_.valid, armed_sample_.timestamp,
            armed_sample_.timestamp_sample, now, config_.maximum_arm_mode_age_us);
        const bool mode_fresh = fresh(
            mode_sample_.valid, mode_sample_.timestamp,
            mode_sample_.timestamp_sample, now, config_.maximum_arm_mode_age_us);
        const bool enabled = armed_fresh && armed_sample_.armed && mode_fresh &&
            (mode_sample_.altitude_enabled || mode_sample_.auto_takeoff_enabled);
        if (!enabled) {
            reset();
            publish_invalid(now);
            schedule_next();
            return;
        }

        const bool inputs_fresh =
            fresh(position_sample_.valid && position_sample_.vz_valid,
                  position_sample_.timestamp, position_sample_.timestamp_sample,
                  now, config_.controller.maximum_position_age_us) &&
            fresh(trajectory_sample_.valid, trajectory_sample_.timestamp,
                  trajectory_sample_.timestamp_sample, now,
                  config_.maximum_trajectory_age_us) &&
            fresh(land_sample_.valid, land_sample_.timestamp,
                  land_sample_.timestamp_sample, now, config_.maximum_land_age_us) &&
            fresh(allocation_sample_.valid, allocation_sample_.timestamp,
                  allocation_sample_.timestamp_sample, now,
                  config_.maximum_allocator_age_us) &&
            fresh(failsafe_flags_sample_.valid, failsafe_flags_sample_.timestamp,
                  failsafe_flags_sample_.timestamp_sample, now,
                  config_.maximum_failsafe_flags_age_us);
        if (!inputs_fresh) {
            reset();
            publish_invalid(now);
            schedule_next();
            return;
        }

        if (new_position && have_previous_position_sample_) {
            if (position_sample_.timestamp_sample == previous_position_sample_us_) {
                // A republished snapshot is not a new control epoch. Keep the
                // current controller state and let the periodic freshness gate run.
                new_position = false;
            } else if (position_sample_.timestamp_sample < previous_position_sample_us_) {
                reset();
                publish_invalid(now);
                schedule_next();
                return;
            }
        }

        if (new_position) {
            float dt = config_.nominal_dt_s;
            if (have_previous_update_) {
                if (now <= previous_update_us_ ||
                    now - previous_update_us_ > config_.maximum_control_dt_us) {
                    reset();
                    previous_update_us_ = now;
                    have_previous_update_ = true;
                    publish_invalid(now);
                    schedule_next();
                    return;
                }
                dt = static_cast<float>(now - previous_update_us_) * 1.0e-6F;
            }

            float z_setpoint_m = trajectory_sample_.z_m;
            float vertical_speed_setpoint_m_s = trajectory_sample_.vz_m_s;
            if (!apply_failsafe_override(
                    failsafe_flags_sample_, position_sample_,
                    z_setpoint_m, vertical_speed_setpoint_m_s)) {
                reset();
                publish_invalid(now);
                schedule_next();
                return;
            }

            const bool upward_trajectory_request =
                (std::isfinite(vertical_speed_setpoint_m_s) &&
                 vertical_speed_setpoint_m_s < -config_.takeoff_speed_threshold_m_s) ||
                (position_sample_.z_valid && std::isfinite(z_setpoint_m) &&
                 z_setpoint_m <
                     position_sample_.z_m - config_.takeoff_altitude_threshold_m);
            // FlightModeManager's explicit Takeoff task publishes an upward
            // trajectory even when the manual control loop is disabled.
            const bool takeoff_request =
                mode_sample_.auto_takeoff_enabled || upward_trajectory_request;
            const bool on_ground = land_sample_.ground_contact || land_sample_.landed;
            (void)takeoff_.update(true, takeoff_request, on_ground, now);

            // Only the allocator's thrust-limit bit affects vertical anti-windup.
            const bool thrust_saturated =
                (allocation_sample_.saturation_flags & 0x08U) != 0U;

            // NaN optional trajectory fields mean "no additional command".
            // Infinity is passed through and rejected by the controller.
            const float tilt_x = std::isnan(trajectory_sample_.tilt_x_rad)
                ? 0.0F : trajectory_sample_.tilt_x_rad;
            const float tilt_y = std::isnan(trajectory_sample_.tilt_y_rad)
                ? 0.0F : trajectory_sample_.tilt_y_rad;
            const float yaw = std::isnan(trajectory_sample_.yaw_rad)
                ? 0.0F : trajectory_sample_.yaw_rad;

            float takeoff_ramp = takeoff_.ramp_fraction(now);
            // The controller may be enabled in an already-airborne vehicle.
            // Do not hold collective at zero just because this local state
            // machine did not observe the original takeoff ramp.
            if (takeoff_.state() == TakeoffState::ReadyForTakeoff && !on_ground) {
                takeoff_ramp = 1.0F;
            }

            msg::VehicleThrustSetpoint thrust{};
            msg::VehicleAttitudeSetpoint attitude{};
            const bool valid = controller_.update(
                position_sample_, z_setpoint_m,
                vertical_speed_setpoint_m_s, tilt_x, tilt_y, yaw,
                dt, now, thrust, attitude,
                takeoff_ramp, thrust_saturated,
                trajectory_sample_.yawspeed_rad_s);
            last_update_valid_.store(valid, std::memory_order_release);
            if (valid) {
                (void)attitude_output_.publish(attitude);
                (void)thrust_output_.publish(thrust);
            } else {
                publish_invalid(now);
            }
            previous_update_us_ = now;
            previous_position_sample_us_ = position_sample_.timestamp_sample;
            have_previous_update_ = true;
            have_previous_position_sample_ = true;
        }
        schedule_next();
    }

private:
    [[nodiscard]] static bool fresh(
        const bool valid, const std::uint64_t timestamp,
        const std::uint64_t sample_time, const std::uint64_t now,
        const std::uint64_t max_age) noexcept
    {
        return valid && now >= sample_time && now - sample_time <= max_age &&
            (timestamp == 0U || now >= timestamp);
    }

    void reset() noexcept
    {
        controller_.reset();
        takeoff_.reset();
        previous_update_us_ = 0U;
        previous_position_sample_us_ = 0U;
        have_previous_update_ = false;
        have_previous_position_sample_ = false;
        last_update_valid_.store(false, std::memory_order_release);
    }

    void publish_invalid(const std::uint64_t now) noexcept
    {
        msg::VehicleAttitudeSetpoint attitude{};
        msg::VehicleThrustSetpoint thrust{};
        attitude.timestamp = now;
        thrust.timestamp = now;
        attitude.timestamp_sample = position_sample_.timestamp_sample;
        thrust.timestamp_sample = position_sample_.timestamp_sample;
        (void)attitude_output_.publish(attitude);
        (void)thrust_output_.publish(thrust);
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
    middleware::uorb::Subscription<msg::VehicleLocalPosition> position_subscription_;
    middleware::uorb::Subscription<msg::TrajectorySetpoint> trajectory_subscription_;
    middleware::uorb::Subscription<msg::ActuatorArmed> armed_subscription_;
    middleware::uorb::Subscription<msg::VehicleLandDetected> land_subscription_;
    middleware::uorb::Subscription<msg::VehicleControlMode> mode_subscription_;
    middleware::uorb::Subscription<msg::ControlAllocatorStatus> allocation_subscription_;
    middleware::uorb::Subscription<msg::FailsafeFlags> failsafe_flags_subscription_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLocalPosition,
        middleware::work_queue::WorkItem> position_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::TrajectorySetpoint,
        middleware::work_queue::WorkItem> trajectory_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ActuatorArmed,
        middleware::work_queue::WorkItem> armed_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLandDetected,
        middleware::work_queue::WorkItem> land_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleControlMode,
        middleware::work_queue::WorkItem> mode_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ControlAllocatorStatus,
        middleware::work_queue::WorkItem> allocation_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::FailsafeFlags,
        middleware::work_queue::WorkItem> failsafe_flags_callback_;
    middleware::uorb::Topic<msg::VehicleAttitudeSetpoint>& attitude_output_;
    middleware::uorb::Topic<msg::VehicleThrustSetpoint>& thrust_output_;
    PositionControlModuleConfig config_{};
    PositionControl controller_{};
    TakeoffHandling takeoff_{};
    msg::VehicleLocalPosition position_sample_{};
    msg::TrajectorySetpoint trajectory_sample_{};
    msg::ActuatorArmed armed_sample_{};
    msg::VehicleLandDetected land_sample_{};
    msg::VehicleControlMode mode_sample_{};
    msg::ControlAllocatorStatus allocation_sample_{};
    msg::FailsafeFlags failsafe_flags_sample_{};
    std::uint64_t previous_update_us_{0U};
    std::uint64_t previous_position_sample_us_{0U};
    bool have_previous_update_{false};
    bool have_previous_position_sample_{false};
};

} // namespace shahbaz::modules::mc_pos_control
