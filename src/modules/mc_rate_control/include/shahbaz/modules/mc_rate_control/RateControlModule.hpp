/**
 * @file RateControlModule.hpp
 * @brief Three-axis multicopter rate controller and callback-driven WorkQueue module.
 */
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "messages.hpp"
#include "shahbaz/pid/PID.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"

namespace shahbaz::modules::mc_rate_control {

struct RateControlConfig final {
    pid::RateConfig controller{};
    float derivative_filter_tau_s{0.02F};
    float maximum_dt_s{0.02F};
    float maximum_dt_mismatch_s{0.002F};
    std::uint64_t maximum_sample_gap_us{20000U};
    std::uint64_t maximum_imu_age_us{20000U};
    std::uint64_t maximum_setpoint_age_us{20000U};
    std::uint64_t maximum_allocator_age_us{20000U};
    std::uint64_t maximum_land_age_us{250000U};

    [[nodiscard]] bool valid() const noexcept
    {
        return controller.kp.is_finite() && controller.ki.is_finite() &&
               controller.kd.is_finite() && controller.kff.is_finite() &&
               std::isfinite(controller.max_rate_error) &&
               controller.max_rate_error > 0.0F &&
               std::isfinite(controller.max_torque) &&
               controller.max_torque > 0.0F &&
               std::isfinite(derivative_filter_tau_s) &&
               derivative_filter_tau_s >= 0.0F &&
               std::isfinite(maximum_dt_s) && maximum_dt_s > 0.0F &&
               std::isfinite(maximum_dt_mismatch_s) &&
               maximum_dt_mismatch_s >= 0.0F &&
               maximum_sample_gap_us > 0U &&
               maximum_imu_age_us > 0U &&
               maximum_setpoint_age_us > 0U &&
               maximum_allocator_age_us > 0U &&
               maximum_land_age_us > 0U;
    }
};

/**
 * @brief Pure, Host-testable control step.
 *
 * The D term uses filtered derivative of measured body rate (not setpoint
 * derivative). Allocator saturation only blocks integral growth farther into
 * the saturated direction. The controller never creates a collective-thrust
 * command; that belongs to the vertical/position controller.
 */
class RateControlCore final {
public:
    explicit RateControlCore(const RateControlConfig& config = {}) noexcept
        : config_(config), controller_(config.controller)
    {
        valid_config_ = config_.valid();
    }

    [[nodiscard]] bool valid_config() const noexcept { return valid_config_; }

    [[nodiscard]] bool update(
        const msg::SensorCombined& imu,
        const msg::VehicleRatesSetpoint& setpoint,
        const msg::VehicleLandDetected& land,
        const msg::ControlAllocatorStatus& allocation,
        const std::uint64_t now_us,
        msg::VehicleTorqueSetpoint& output) noexcept
    {
        output = msg::VehicleTorqueSetpoint{};
        if (!valid_config_ ||
            !fresh(imu.valid && (imu.valid_flags & 0x01U) != 0U,
                   imu.timestamp, imu.timestamp_sample, now_us,
                   config_.maximum_imu_age_us) ||
            !fresh(setpoint.valid, setpoint.timestamp, setpoint.timestamp_sample,
                   now_us, config_.maximum_setpoint_age_us) ||
            !fresh(land.valid, land.timestamp, land.timestamp_sample,
                   now_us, config_.maximum_land_age_us) ||
            !fresh(allocation.valid, allocation.timestamp,
                   allocation.timestamp_sample, now_us,
                   config_.maximum_allocator_age_us) ||
            !std::isfinite(imu.gyro_integral_dt_s) ||
            imu.gyro_integral_dt_s <= 0.0F ||
            imu.gyro_integral_dt_s > config_.maximum_dt_s ||
            !finite3(imu.gyro_rad) ||
            !std::isfinite(setpoint.roll_rad_s) ||
            !std::isfinite(setpoint.pitch_rad_s) ||
            !std::isfinite(setpoint.yaw_rad_s)) {
            reset();
            return false;
        }

        const std::uint64_t sample_time_us = imu.timestamp_sample;
        if (have_previous_sample_ && sample_time_us <= previous_sample_time_us_) {
            reset();
            return false;
        }

        const float dt_s = imu.gyro_integral_dt_s;
        math::Vector3f measured_rate{
            imu.gyro_rad[0U], imu.gyro_rad[1U], imu.gyro_rad[2U]};
        math::Vector3f angular_acceleration{};

        if (have_previous_sample_) {
            const std::uint64_t delta_us = sample_time_us - previous_sample_time_us_;
            if (delta_us == 0U || delta_us > config_.maximum_sample_gap_us) {
                reset();
                return false;
            }
            const float sample_dt_s = static_cast<float>(delta_us) * 1.0e-6F;
            if (!std::isfinite(sample_dt_s) ||
                std::fabs(sample_dt_s - dt_s) > config_.maximum_dt_mismatch_s) {
                reset();
                return false;
            }

            const math::Vector3f raw_derivative =
                (measured_rate - previous_rate_) / sample_dt_s;
            if (!raw_derivative.is_finite()) {
                reset();
                return false;
            }

            const double tau = static_cast<double>(config_.derivative_filter_tau_s);
            const double dt = static_cast<double>(sample_dt_s);
            const double alpha = tau <= 0.0 ? 1.0 : dt / (tau + dt);
            const double filtered_x = static_cast<double>(filtered_derivative_.x) +
                alpha * (static_cast<double>(raw_derivative.x) - filtered_derivative_.x);
            const double filtered_y = static_cast<double>(filtered_derivative_.y) +
                alpha * (static_cast<double>(raw_derivative.y) - filtered_derivative_.y);
            const double filtered_z = static_cast<double>(filtered_derivative_.z) +
                alpha * (static_cast<double>(raw_derivative.z) - filtered_derivative_.z);
            constexpr double kFloatMax =
                static_cast<double>(std::numeric_limits<float>::max());
            if (!std::isfinite(filtered_x) || !std::isfinite(filtered_y) ||
                !std::isfinite(filtered_z) || std::fabs(filtered_x) > kFloatMax ||
                std::fabs(filtered_y) > kFloatMax || std::fabs(filtered_z) > kFloatMax) {
                reset();
                return false;
            }
            filtered_derivative_ = {
                static_cast<float>(filtered_x),
                static_cast<float>(filtered_y),
                static_cast<float>(filtered_z)};
            angular_acceleration = filtered_derivative_;
        }

        pid::Saturation saturation{};
        const float error[3U]{
            setpoint.roll_rad_s - measured_rate.x,
            setpoint.pitch_rad_s - measured_rate.y,
            setpoint.yaw_rad_s - measured_rate.z};
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            const bool limited =
                (allocation.saturation_flags & static_cast<std::uint8_t>(1U << axis)) != 0U;
            saturation.positive[axis] = limited && error[axis] > 0.0F;
            saturation.negative[axis] = limited && error[axis] < 0.0F;
        }

        const math::Vector3f torque = controller_.update(
            {setpoint.roll_rad_s, setpoint.pitch_rad_s, setpoint.yaw_rad_s},
            measured_rate,
            angular_acceleration,
            dt_s,
            land.landed,
            saturation);
        if (!torque.is_finite()) {
            reset();
            return false;
        }

        output.timestamp = now_us;
        output.timestamp_sample = sample_time_us;
        output.xyz[0U] = torque.x;
        output.xyz[1U] = torque.y;
        output.xyz[2U] = torque.z;
        output.valid = true;

        previous_rate_ = measured_rate;
        previous_sample_time_us_ = sample_time_us;
        have_previous_sample_ = true;
        return true;
    }

    void reset() noexcept
    {
        controller_.resetIntegral();
        previous_rate_ = {};
        filtered_derivative_ = {};
        previous_sample_time_us_ = 0U;
        have_previous_sample_ = false;
    }

    [[nodiscard]] math::Vector3f integral() const noexcept
    {
        return controller_.integral();
    }

private:
    [[nodiscard]] static bool finite3(const float values[3U]) noexcept
    {
        return std::isfinite(values[0U]) &&
               std::isfinite(values[1U]) &&
               std::isfinite(values[2U]);
    }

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

    RateControlConfig config_{};
    pid::RateControl controller_{};
    math::Vector3f previous_rate_{};
    math::Vector3f filtered_derivative_{};
    std::uint64_t previous_sample_time_us_{0U};
    bool valid_config_{false};
    bool have_previous_sample_{false};
};

/**
 * @brief uORB/WorkQueue adapter for the high-rate torque-control loop.
 *
 * Callbacks only wake the work item. A new IMU sample is the sole event that
 * advances the controller. A bounded periodic wake expires stale inputs even
 * when all publishers stop. FaultReporter is a non-blocking handoff for the
 * Commander/health task and is called only when the failure state changes.
 */
class RateControlModule final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;
    using FaultReporter = void (*)(void*, bool, std::uint64_t) noexcept;

    struct RuntimeConfig final {
        RateControlConfig control{};
        std::uint64_t update_interval_us{4000U};

        [[nodiscard]] bool valid() const noexcept
        {
            return control.valid() && update_interval_us > 0U;
        }
    };

    RateControlModule(
        middleware::work_queue::WorkQueue& rate_control_queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::SensorCombined>& imu_topic,
        middleware::uorb::Topic<msg::VehicleRatesSetpoint>& setpoint_topic,
        middleware::uorb::Topic<msg::ControlAllocatorStatus>& allocation_topic,
        middleware::uorb::Topic<msg::VehicleLandDetected>& land_topic,
        middleware::uorb::Topic<msg::ActuatorArmed>& armed_topic,
        middleware::uorb::Topic<msg::VehicleControlMode>& control_mode_topic,
        middleware::uorb::Topic<msg::VehicleTorqueSetpoint>& torque_topic) noexcept
        : RateControlModule(
              rate_control_queue, clock_now, clock_context,
              imu_topic, setpoint_topic, allocation_topic, land_topic,
              armed_topic, control_mode_topic, torque_topic,
              RuntimeConfig{}, nullptr, nullptr)
    {
    }

    RateControlModule(
        middleware::work_queue::WorkQueue& rate_control_queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::SensorCombined>& imu_topic,
        middleware::uorb::Topic<msg::VehicleRatesSetpoint>& setpoint_topic,
        middleware::uorb::Topic<msg::ControlAllocatorStatus>& allocation_topic,
        middleware::uorb::Topic<msg::VehicleLandDetected>& land_topic,
        middleware::uorb::Topic<msg::ActuatorArmed>& armed_topic,
        middleware::uorb::Topic<msg::VehicleControlMode>& control_mode_topic,
        middleware::uorb::Topic<msg::VehicleTorqueSetpoint>& torque_topic,
        const RuntimeConfig& config,
        FaultReporter fault_reporter = nullptr,
        void* fault_context = nullptr) noexcept
        : WorkItem(rate_control_queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          imu_subscription_(imu_topic),
          setpoint_subscription_(setpoint_topic),
          allocation_subscription_(allocation_topic),
          land_subscription_(land_topic),
          armed_subscription_(armed_topic),
          control_mode_subscription_(control_mode_topic),
          imu_callback_(imu_topic, *this),
          setpoint_callback_(setpoint_topic, *this),
          allocation_callback_(allocation_topic, *this),
          land_callback_(land_topic, *this),
          armed_callback_(armed_topic, *this),
          control_mode_callback_(control_mode_topic, *this),
          torque_topic_(torque_topic),
          config_(config),
          core_(config.control),
          fault_reporter_(fault_reporter),
          fault_context_(fault_context)
    {
    }

    RateControlModule(const RateControlModule&) = delete;
    RateControlModule& operator=(const RateControlModule&) = delete;

    ~RateControlModule() override
    {
        active_.store(false, std::memory_order_release);
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr && config_.valid() && core_.valid_config() &&
               imu_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               setpoint_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               allocation_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               land_callback_.status() == middleware::uorb::TopicStatus::Ok &&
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
        set_control_failure(false, clock_now_ != nullptr ? clock_now_(clock_context_) : 0U);
        return ScheduleClear();
    }

    [[nodiscard]] bool control_failure() const noexcept
    {
        return control_failure_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool last_update_valid() const noexcept
    {
        return last_update_valid_.load(std::memory_order_acquire);
    }
    [[nodiscard]] const RateControlCore& core() const noexcept { return core_; }

    void Run() noexcept override
    {
        if (!active_.load(std::memory_order_acquire) || clock_now_ == nullptr) {
            return;
        }

        bool new_imu = false;
        msg::SensorCombined next_imu{};
        if (imu_subscription_.update(next_imu)) {
            imu_sample_ = next_imu;
            new_imu = true;
        }
        msg::VehicleRatesSetpoint next_setpoint{};
        if (setpoint_subscription_.update(next_setpoint)) {
            setpoint_sample_ = next_setpoint;
        }
        msg::ControlAllocatorStatus next_allocation{};
        if (allocation_subscription_.update(next_allocation)) {
            allocation_sample_ = next_allocation;
        }
        msg::VehicleLandDetected next_land{};
        if (land_subscription_.update(next_land)) {
            land_sample_ = next_land;
        }
        msg::ActuatorArmed next_armed{};
        if (armed_subscription_.update(next_armed)) {
            armed_sample_ = next_armed;
        }
        msg::VehicleControlMode next_control_mode{};
        if (control_mode_subscription_.update(next_control_mode)) {
            control_mode_sample_ = next_control_mode;
        }

        const std::uint64_t now_us = clock_now_(clock_context_);
        if (reset_pending_.exchange(false, std::memory_order_acq_rel)) {
            core_.reset();
        }
        const bool armed_known = fresh_message(
            armed_sample_.valid, armed_sample_.timestamp,
            armed_sample_.timestamp_sample, now_us,
            config_.control.maximum_land_age_us);
        const bool control_mode_known = fresh_message(
            control_mode_sample_.valid, control_mode_sample_.timestamp,
            control_mode_sample_.timestamp_sample, now_us,
            config_.control.maximum_land_age_us);
        const bool control_enabled =
            armed_known && armed_sample_.armed &&
            control_mode_known && control_mode_sample_.rates_enabled;

        if (!control_enabled) {
            core_.reset();
            last_update_valid_.store(false, std::memory_order_release);
            publish_invalid(now_us);
            const bool input_state_missing =
                (armed_sample_.valid && armed_sample_.armed && !armed_known) ||
                (armed_known && armed_sample_.armed && !control_mode_known);
            set_control_failure(input_state_missing, now_us);
            schedule_next();
            return;
        }

        const bool required_inputs_fresh =
            fresh_message(imu_sample_.valid && (imu_sample_.valid_flags & 0x01U) != 0U,
                          imu_sample_.timestamp, imu_sample_.timestamp_sample,
                          now_us, config_.control.maximum_imu_age_us) &&
            fresh_message(setpoint_sample_.valid, setpoint_sample_.timestamp,
                          setpoint_sample_.timestamp_sample, now_us,
                          config_.control.maximum_setpoint_age_us) &&
            fresh_message(allocation_sample_.valid, allocation_sample_.timestamp,
                          allocation_sample_.timestamp_sample, now_us,
                          config_.control.maximum_allocator_age_us) &&
            fresh_message(land_sample_.valid, land_sample_.timestamp,
                          land_sample_.timestamp_sample, now_us,
                          config_.control.maximum_land_age_us);

        if (!required_inputs_fresh) {
            core_.reset();
            last_update_valid_.store(false, std::memory_order_release);
            publish_invalid(now_us);
            set_control_failure(true, now_us);
            schedule_next();
            return;
        }

        if (new_imu) {
            msg::VehicleTorqueSetpoint torque{};
            const bool update_valid = core_.update(
                imu_sample_, setpoint_sample_, land_sample_, allocation_sample_,
                now_us, torque);
            last_update_valid_.store(update_valid, std::memory_order_release);
            if (update_valid) {
                (void)torque_topic_.publish(torque);
                set_control_failure(false, now_us);
            } else {
                publish_invalid(now_us);
                set_control_failure(true, now_us);
            }
        }

        schedule_next();
    }

private:
    [[nodiscard]] static bool fresh_message(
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
        msg::VehicleTorqueSetpoint invalid{};
        invalid.timestamp = now_us;
        invalid.timestamp_sample = imu_sample_.timestamp_sample;
        (void)torque_topic_.publish(invalid);
    }

    void set_control_failure(
        const bool failed, const std::uint64_t timestamp_us) noexcept
    {
        const bool previous = control_failure_.exchange(failed, std::memory_order_acq_rel);
        if (previous == failed) {
            return;
        }
        if (fault_reporter_ != nullptr) {
            fault_reporter_(fault_context_, failed, timestamp_us);
        }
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

    middleware::uorb::Subscription<msg::SensorCombined> imu_subscription_;
    middleware::uorb::Subscription<msg::VehicleRatesSetpoint> setpoint_subscription_;
    middleware::uorb::Subscription<msg::ControlAllocatorStatus> allocation_subscription_;
    middleware::uorb::Subscription<msg::VehicleLandDetected> land_subscription_;
    middleware::uorb::Subscription<msg::ActuatorArmed> armed_subscription_;
    middleware::uorb::Subscription<msg::VehicleControlMode> control_mode_subscription_;

    middleware::uorb::SubscriptionCallbackWorkItem<msg::SensorCombined,
        middleware::work_queue::WorkItem> imu_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleRatesSetpoint,
        middleware::work_queue::WorkItem> setpoint_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ControlAllocatorStatus,
        middleware::work_queue::WorkItem> allocation_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLandDetected,
        middleware::work_queue::WorkItem> land_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ActuatorArmed,
        middleware::work_queue::WorkItem> armed_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleControlMode,
        middleware::work_queue::WorkItem> control_mode_callback_;

    middleware::uorb::Topic<msg::VehicleTorqueSetpoint>& torque_topic_;
    RuntimeConfig config_{};
    RateControlCore core_{};
    FaultReporter fault_reporter_{nullptr};
    void* fault_context_{nullptr};

    msg::SensorCombined imu_sample_{};
    msg::VehicleRatesSetpoint setpoint_sample_{};
    msg::ControlAllocatorStatus allocation_sample_{};
    msg::VehicleLandDetected land_sample_{};
    msg::ActuatorArmed armed_sample_{};
    msg::VehicleControlMode control_mode_sample_{};
    std::atomic<bool> control_failure_{false};
    std::atomic<bool> last_update_valid_{false};
};

} // namespace shahbaz::modules::mc_rate_control
