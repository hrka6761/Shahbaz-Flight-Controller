/**
 * @file CommanderModule.hpp
 * @brief uORB/WorkQueue adapter for Commander policy and status publication.
 */
#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/commander/Commander.hpp"

namespace shahbaz::modules::commander {

struct CommanderModuleConfig final {
    std::uint64_t health_max_age_us{250000U};
    std::uint64_t imu_max_age_us{250000U};
    std::uint64_t air_max_age_us{250000U};
    std::uint64_t tof_max_age_us{250000U};
    std::uint64_t attitude_max_age_us{250000U};
    std::uint64_t position_max_age_us{250000U};
    std::uint64_t land_max_age_us{250000U};
    std::uint64_t link_max_age_us{250000U};
    std::uint64_t manual_max_age_us{250000U};
    std::uint64_t command_max_age_us{250000U};
    std::uint64_t update_interval_us{20000U};

    [[nodiscard]] bool valid() const noexcept
    {
        return health_max_age_us > 0U && imu_max_age_us > 0U &&
            air_max_age_us > 0U && tof_max_age_us > 0U &&
            attitude_max_age_us > 0U && position_max_age_us > 0U &&
            land_max_age_us > 0U && link_max_age_us > 0U &&
            manual_max_age_us > 0U && command_max_age_us > 0U &&
            update_interval_us > 0U;
    }
};

/**
 * @brief Runs Commander in the flight-control WorkQueue.
 *
 * Commands are accepted only from the authenticated current link owner and
 * only when their monotonic timestamps and sequence are fresh. WifiLink owns
 * the control lease; this adapter observes the accepted owner/takeover state.
 *
 * The adapter publishes VehicleStatus, ActuatorArmed, LedControl and
 * FailsafeFlags. It never writes motor or actuator topics.
 */
class CommanderModule final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    CommanderModule(
        middleware::work_queue::WorkQueue& flight_control_queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::SensorCombined>& imu_topic,
        middleware::uorb::Topic<msg::VehicleAirData>& air_topic,
        middleware::uorb::Topic<msg::DistanceSensor>& tof_topic,
        middleware::uorb::Topic<msg::VehicleAttitude>& attitude_topic,
        middleware::uorb::Topic<msg::VehicleLocalPosition>& position_topic,
        middleware::uorb::Topic<msg::LinkStatus>& link_topic,
        middleware::uorb::Topic<msg::VehicleLandDetected>& land_topic,
        middleware::uorb::Topic<msg::ManualControlSetpoint>& manual_topic,
        middleware::uorb::Topic<msg::VehicleCommand>& command_topic,
        middleware::uorb::Topic<msg::ActuatorOutputStatus>& actuator_topic,
        middleware::uorb::Topic<msg::VehicleStatus>& status_topic,
        middleware::uorb::Topic<msg::ActuatorArmed>& armed_topic,
        middleware::uorb::Topic<msg::LedControl>& led_topic,
        middleware::uorb::Topic<msg::FailsafeFlags>& failsafe_flags_topic,
        const CommanderModuleConfig& config = {}) noexcept
        : WorkItem(flight_control_queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          imu_subscription_(imu_topic),
          air_subscription_(air_topic),
          tof_subscription_(tof_topic),
          attitude_subscription_(attitude_topic),
          position_subscription_(position_topic),
          link_subscription_(link_topic),
          land_subscription_(land_topic),
          manual_subscription_(manual_topic),
          command_subscription_(command_topic),
          actuator_subscription_(actuator_topic),
          imu_callback_(imu_topic, *this),
          air_callback_(air_topic, *this),
          tof_callback_(tof_topic, *this),
          attitude_callback_(attitude_topic, *this),
          position_callback_(position_topic, *this),
          link_callback_(link_topic, *this),
          land_callback_(land_topic, *this),
          manual_callback_(manual_topic, *this),
          command_callback_(command_topic, *this),
          actuator_callback_(actuator_topic, *this),
          status_topic_(status_topic),
          armed_topic_(armed_topic),
          led_topic_(led_topic),
          failsafe_flags_topic_(failsafe_flags_topic),
          config_(config),
          health_checks_(config.health_max_age_us)
    {
    }

    CommanderModule(const CommanderModule&) = delete;
    CommanderModule& operator=(const CommanderModule&) = delete;

    ~CommanderModule() override
    {
        active_.store(false, std::memory_order_release);
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr && config_.valid() &&
            imu_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            air_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            tof_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            attitude_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            position_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            link_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            land_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            manual_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            command_callback_.status() == middleware::uorb::TopicStatus::Ok &&
            actuator_callback_.status() == middleware::uorb::TopicStatus::Ok;
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        if (!ready()) {
            return middleware::work_queue::WorkQueueStatus::InvalidArgument;
        }
        active_.store(true, std::memory_order_release);
        const auto result = ScheduleNow();
        if (result != middleware::work_queue::WorkQueueStatus::Ok) {
            active_.store(false, std::memory_order_release);
        }
        return result;
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        active_.store(false, std::memory_order_release);
        last_update_valid_.store(false, std::memory_order_release);
        return ScheduleClear();
    }

    [[nodiscard]] bool last_update_valid() const noexcept
    {
        return last_update_valid_.load(std::memory_order_acquire);
    }

    [[nodiscard]] const Commander& commander() const noexcept { return commander_; }

    void Run() noexcept override
    {
        if (!active_.load(std::memory_order_acquire) || clock_now_ == nullptr) {
            return;
        }

        update_samples();
        const std::uint64_t now_us = clock_now_(clock_context_);
        if (now_us == 0U) {
            last_update_valid_.store(false, std::memory_order_release);
            schedule_next();
            return;
        }

        const bool link_fresh = fresh_link(now_us);
        update_takeover_sequence_window(link_fresh);
        const bool imu_fresh = fresh_imu(now_us);
        const bool air_fresh = fresh_air(now_us);
        const bool tof_fresh = fresh_tof(now_us);
        const bool attitude_fresh = fresh_attitude(now_us);
        const bool position_fresh = fresh_position(now_us);

        HealthInputs health_input{
            imu_sample_, air_sample_, tof_sample_,
            attitude_sample_, position_sample_, link_sample_};
        health_input.imu.valid = imu_fresh;
        health_input.air.valid = air_fresh;
        health_input.tof.valid = tof_fresh;
        health_input.attitude.valid = attitude_fresh;
        health_input.position.valid = position_fresh;
        health_input.position.z_valid = position_fresh;
        health_input.position.vz_valid = position_fresh;
        const bool owner_link =
            link_fresh && link_sample_.active_client_id != 0U &&
            !link_sample_.awaiting_takeover;
        if (owner_link && link_sample_.timestamp_sample != 0U &&
            link_sample_.timestamp_sample <= now_us) {
            last_owner_heartbeat_us_ = link_sample_.timestamp_sample;
        }
        health_input.link.valid = link_fresh;
        const bool owner_heartbeat_valid =
            owner_link && link_sample_.connected &&
            link_sample_.heartbeat_valid &&
            link_sample_.timestamp_sample != 0U &&
            link_sample_.timestamp_sample <= now_us;
        health_input.link.connected = owner_heartbeat_valid;
        health_input.link.heartbeat_valid = owner_heartbeat_valid;
        health_input.link.timestamp_sample = owner_link
            ? link_sample_.timestamp_sample
            : last_owner_heartbeat_us_;
        const HealthResult health = health_checks_.evaluate(health_input, now_us);

        process_command(now_us, health, link_fresh);

        FailsafeInput failsafe_input{};
        failsafe_input.now = now_us;
        failsafe_input.last_heartbeat = last_owner_heartbeat_us_;
        failsafe_input.heartbeat_valid =
            owner_heartbeat_valid && last_owner_heartbeat_us_ != 0U &&
            last_owner_heartbeat_us_ <= now_us;
        failsafe_input.takeover = owner_link;
        failsafe_input.fresh_command = fresh_manual(now_us);
        failsafe_input.imu_valid = imu_fresh;
        failsafe_input.baro_valid = air_fresh;
        failsafe_input.tof_valid = tof_fresh;
        failsafe_input.tof_sample_time = tof_sample_.timestamp_sample;
        failsafe_input.tof_distance_m = tof_sample_.current_distance_m;
        failsafe_input.land_detected_valid = fresh(
            land_sample_.valid, land_sample_.timestamp,
            land_sample_.timestamp_sample, now_us, config_.land_max_age_us);
        failsafe_input.landed = land_sample_.landed;

        commander_.tick(failsafe_input);
        msg::LinkStatus led_link = link_sample_;
        led_link.valid = link_fresh;
        led_link.connected = owner_heartbeat_valid;
        led_link.heartbeat_valid = owner_heartbeat_valid;
        commander_.update_led(led_link, now_us);
        publish_outputs(now_us);
        schedule_next();
    }

private:
    void update_samples() noexcept
    {
        msg::SensorCombined imu{};
        if (imu_subscription_.update(imu)) imu_sample_ = imu;
        msg::VehicleAirData air{};
        if (air_subscription_.update(air)) air_sample_ = air;
        msg::DistanceSensor tof{};
        if (tof_subscription_.update(tof)) tof_sample_ = tof;
        msg::VehicleAttitude attitude{};
        if (attitude_subscription_.update(attitude)) attitude_sample_ = attitude;
        msg::VehicleLocalPosition position{};
        if (position_subscription_.update(position)) position_sample_ = position;
        msg::LinkStatus link{};
        if (link_subscription_.update(link)) link_sample_ = link;
        msg::VehicleLandDetected land{};
        if (land_subscription_.update(land)) land_sample_ = land;
        msg::ManualControlSetpoint manual{};
        if (manual_subscription_.update(manual)) manual_sample_ = manual;
        msg::VehicleCommand command{};
        if (command_subscription_.update(command)) {
            command_sample_ = command;
            command_pending_ = true;
        }
        msg::ActuatorOutputStatus actuator{};
        if (actuator_subscription_.update(actuator)) {
            actuator_sample_ = actuator;
            actuator_pending_ = true;
        }
    }

    [[nodiscard]] bool fresh_link(const std::uint64_t now_us) const noexcept
    {
        return fresh(
            link_sample_.valid, link_sample_.timestamp,
            link_sample_.timestamp, now_us, config_.link_max_age_us);
    }

    [[nodiscard]] bool fresh_imu(const std::uint64_t now_us) const noexcept
    {
        return fresh(
                imu_sample_.valid, imu_sample_.timestamp,
                imu_sample_.timestamp_sample, now_us, config_.imu_max_age_us) &&
            (imu_sample_.valid_flags & 0x03U) == 0x03U &&
            std::isfinite(imu_sample_.gyro_rad[0U]) &&
            std::isfinite(imu_sample_.gyro_rad[1U]) &&
            std::isfinite(imu_sample_.gyro_rad[2U]) &&
            std::isfinite(imu_sample_.accel_m_s2[0U]) &&
            std::isfinite(imu_sample_.accel_m_s2[1U]) &&
            std::isfinite(imu_sample_.accel_m_s2[2U]);
    }

    [[nodiscard]] bool fresh_air(const std::uint64_t now_us) const noexcept
    {
        return fresh(
                air_sample_.valid, air_sample_.timestamp,
                air_sample_.timestamp_sample, now_us, config_.air_max_age_us) &&
            std::isfinite(air_sample_.pressure_pa) &&
            std::isfinite(air_sample_.temperature_c) &&
            std::isfinite(air_sample_.baro_alt_rel_m);
    }

    [[nodiscard]] bool fresh_tof(const std::uint64_t now_us) const noexcept
    {
        return fresh(
                tof_sample_.valid, tof_sample_.timestamp,
                tof_sample_.timestamp_sample, now_us, config_.tof_max_age_us) &&
            tof_sample_.range_status == 0U &&
            tof_sample_.signal_quality > 0U &&
            tof_sample_.signal_quality <= 100U &&
            std::isfinite(tof_sample_.min_distance_m) &&
            std::isfinite(tof_sample_.max_distance_m) &&
            std::isfinite(tof_sample_.current_distance_m) &&
            tof_sample_.min_distance_m >= 0.0F &&
            tof_sample_.max_distance_m > tof_sample_.min_distance_m &&
            tof_sample_.current_distance_m >= tof_sample_.min_distance_m &&
            tof_sample_.current_distance_m <= tof_sample_.max_distance_m;
    }

    [[nodiscard]] bool fresh_attitude(const std::uint64_t now_us) const noexcept
    {
        if (!fresh(
                attitude_sample_.valid, attitude_sample_.timestamp,
                attitude_sample_.timestamp_sample, now_us,
                config_.attitude_max_age_us)) {
            return false;
        }
        float norm_squared = 0.0F;
        for (const float component : attitude_sample_.q) {
            if (!std::isfinite(component)) return false;
            norm_squared += component * component;
        }
        return std::isfinite(norm_squared) &&
            norm_squared >= 0.81F && norm_squared <= 1.21F;
    }

    [[nodiscard]] bool fresh_position(const std::uint64_t now_us) const noexcept
    {
        return fresh(
                position_sample_.valid, position_sample_.timestamp,
                position_sample_.timestamp_sample, now_us,
                config_.position_max_age_us) &&
            position_sample_.z_valid && position_sample_.vz_valid &&
            std::isfinite(position_sample_.z_m) &&
            std::isfinite(position_sample_.vz_m_s);
    }

    [[nodiscard]] bool fresh_manual(const std::uint64_t now_us) const noexcept
    {
        return fresh(
                manual_sample_.valid, manual_sample_.timestamp,
                manual_sample_.timestamp_sample, now_us,
                config_.manual_max_age_us) &&
            std::isfinite(manual_sample_.roll) &&
            std::isfinite(manual_sample_.pitch) &&
            std::isfinite(manual_sample_.yaw) &&
            std::isfinite(manual_sample_.throttle) &&
            manual_sample_.seq != 0U &&
            manual_sample_.roll >= -1.0F && manual_sample_.roll <= 1.0F &&
            manual_sample_.pitch >= -1.0F && manual_sample_.pitch <= 1.0F &&
            manual_sample_.yaw >= -1.0F && manual_sample_.yaw <= 1.0F &&
            manual_sample_.throttle >= 0.0F && manual_sample_.throttle <= 1.0F;
    }

    void update_takeover_sequence_window(const bool link_fresh) noexcept
    {
        if (!link_fresh) {
            return;
        }
        if (link_sample_.control_lease_generation != 0U) {
            if (link_sample_.control_lease_generation !=
                last_control_lease_generation_) {
                // Generation is authoritative even if a brief pending
                // snapshot was coalesced before this WorkItem ran.
                last_control_lease_generation_ =
                    link_sample_.control_lease_generation;
                last_command_client_id_ = 0U;
                last_command_sequence_ = 0U;
                takeover_pending_seen_ = false;
            }
            return;
        }
        if (link_sample_.awaiting_takeover) {
            takeover_pending_seen_ = true;
        } else if (takeover_pending_seen_ &&
                   link_sample_.active_client_id != 0U) {
            // Compatibility fallback for Host fixtures without generation.
            last_command_client_id_ = 0U;
            last_command_sequence_ = 0U;
            takeover_pending_seen_ = false;
        }
    }

    [[nodiscard]] static bool fresh(
        const bool valid,
        const std::uint64_t timestamp_us,
        const std::uint64_t sample_time_us,
        const std::uint64_t now_us,
        const std::uint64_t maximum_age_us) noexcept
    {
        return valid && timestamp_us != 0U && sample_time_us != 0U &&
            timestamp_us <= now_us && sample_time_us <= now_us &&
            (now_us - sample_time_us) <= maximum_age_us;
    }

    void process_command(
        const std::uint64_t now_us,
        const HealthResult& health,
        const bool link_fresh) noexcept
    {
        if (actuator_pending_) {
            commander_.handle_actuator_output_status(actuator_sample_);
            actuator_pending_ = false;
        }
        if (!command_pending_) {
            return;
        }
        command_pending_ = false;

        if (!fresh(
                command_sample_.valid, command_sample_.timestamp,
                command_sample_.timestamp_sample, now_us,
                config_.command_max_age_us) ||
            !link_fresh || link_sample_.active_client_id == 0U ||
            link_sample_.awaiting_takeover ||
            command_sample_.source_client_id != link_sample_.active_client_id ||
            command_sample_.sequence == 0U) {
            return;
        }

        if (last_command_client_id_ != command_sample_.source_client_id) {
            last_command_client_id_ = command_sample_.source_client_id;
            last_command_sequence_ = 0U;
        }
        if (command_sample_.sequence <= last_command_sequence_) {
            return;
        }
        last_command_sequence_ = command_sample_.sequence;

        switch (command_sample_.command) {
        case msg::VehicleCommandId::Arm:
            (void)commander_.arm(health, now_us);
            break;
        case msg::VehicleCommandId::Disarm:
            commander_.disarm(now_us);
            break;
        case msg::VehicleCommandId::Takeoff:
            (void)commander_.request_auto_takeoff(true);
            break;
        case msg::VehicleCommandId::Land:
            (void)commander_.request_auto_land(true);
            break;
        case msg::VehicleCommandId::TakeoverControl:
            // WifiLink owns and has already validated the control-lease claim.
            break;
        }
    }

    void publish_outputs(const std::uint64_t now_us) noexcept
    {
        msg::FailsafeFlags flags{};
        flags.timestamp = now_us;
        flags.timestamp_sample = now_us;
        flags.sensor_failure =
            !fresh_imu(now_us) || !fresh_air(now_us) || !fresh_tof(now_us);
        flags.estimator_failure =
            !fresh_attitude(now_us) || !fresh_position(now_us);
        const FailsafeOutput& failsafe = commander_.failsafe_output();
        const bool owner_heartbeat_valid =
            fresh_link(now_us) && link_sample_.active_client_id != 0U &&
            !link_sample_.awaiting_takeover && link_sample_.connected &&
            link_sample_.heartbeat_valid &&
            link_sample_.timestamp_sample != 0U &&
            link_sample_.timestamp_sample <= now_us;
        flags.link_lost = !owner_heartbeat_valid &&
            now_us >= last_owner_heartbeat_us_ &&
            (now_us - last_owner_heartbeat_us_) >
                FailsafeMachine::kCommsLossTimeoutUs;
        flags.reason = failsafe.reason;
        flags.emergency_descent =
            failsafe.state == FailsafeState::BaroFailureDescend;
        flags.tof_final_land =
            failsafe.state == FailsafeState::TofFinalLand && failsafe.tof_used;
        flags.vertical_speed_setpoint_m_s = flags.emergency_descent
            ? failsafe.vertical_speed_setpoint
            : msg::kInvalidFloat;
        flags.tof_distance_m = flags.tof_final_land
            ? failsafe.tof_distance_m
            : msg::kInvalidFloat;
        flags.control_failure =
            (actuator_sample_.valid &&
             actuator_sample_.fault != msg::ActuatorOutputFault::None) ||
            commander_.armed().force_failsafe;
        flags.valid = true;

        const bool ok =
            status_topic_.publish(commander_.status()) != 0U &&
            armed_topic_.publish(commander_.armed()) != 0U &&
            led_topic_.publish(commander_.led_control()) != 0U &&
            failsafe_flags_topic_.publish(flags) != 0U;
        last_update_valid_.store(ok, std::memory_order_release);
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

    middleware::uorb::Subscription<msg::SensorCombined> imu_subscription_;
    middleware::uorb::Subscription<msg::VehicleAirData> air_subscription_;
    middleware::uorb::Subscription<msg::DistanceSensor> tof_subscription_;
    middleware::uorb::Subscription<msg::VehicleAttitude> attitude_subscription_;
    middleware::uorb::Subscription<msg::VehicleLocalPosition> position_subscription_;
    middleware::uorb::Subscription<msg::LinkStatus> link_subscription_;
    middleware::uorb::Subscription<msg::VehicleLandDetected> land_subscription_;
    middleware::uorb::Subscription<msg::ManualControlSetpoint> manual_subscription_;
    middleware::uorb::Subscription<msg::VehicleCommand> command_subscription_;
    middleware::uorb::Subscription<msg::ActuatorOutputStatus> actuator_subscription_;

    middleware::uorb::SubscriptionCallbackWorkItem<msg::SensorCombined,
        middleware::work_queue::WorkItem> imu_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleAirData,
        middleware::work_queue::WorkItem> air_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::DistanceSensor,
        middleware::work_queue::WorkItem> tof_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleAttitude,
        middleware::work_queue::WorkItem> attitude_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLocalPosition,
        middleware::work_queue::WorkItem> position_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::LinkStatus,
        middleware::work_queue::WorkItem> link_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLandDetected,
        middleware::work_queue::WorkItem> land_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ManualControlSetpoint,
        middleware::work_queue::WorkItem> manual_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleCommand,
        middleware::work_queue::WorkItem> command_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ActuatorOutputStatus,
        middleware::work_queue::WorkItem> actuator_callback_;

    middleware::uorb::Topic<msg::VehicleStatus>& status_topic_;
    middleware::uorb::Topic<msg::ActuatorArmed>& armed_topic_;
    middleware::uorb::Topic<msg::LedControl>& led_topic_;
    middleware::uorb::Topic<msg::FailsafeFlags>& failsafe_flags_topic_;
    CommanderModuleConfig config_{};
    HealthChecks health_checks_{};
    Commander commander_{};

    msg::SensorCombined imu_sample_{};
    msg::VehicleAirData air_sample_{};
    msg::DistanceSensor tof_sample_{};
    msg::VehicleAttitude attitude_sample_{};
    msg::VehicleLocalPosition position_sample_{};
    msg::LinkStatus link_sample_{};
    msg::VehicleLandDetected land_sample_{};
    msg::ManualControlSetpoint manual_sample_{};
    msg::VehicleCommand command_sample_{};
    msg::ActuatorOutputStatus actuator_sample_{};
    std::uint32_t last_command_client_id_{0U};
    std::uint32_t last_command_sequence_{0U};
    std::uint32_t last_control_lease_generation_{0U};
    std::uint64_t last_owner_heartbeat_us_{0U};
    bool command_pending_{false};
    bool actuator_pending_{false};
    bool takeover_pending_seen_{false};
};

} // namespace shahbaz::modules::commander
