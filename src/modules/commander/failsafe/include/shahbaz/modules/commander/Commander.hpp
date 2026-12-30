/**
 * @file Commander.hpp
 * @brief Arming, flight timer, status LED and explicit failsafe outputs.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/modules/commander/HealthChecks.hpp"

namespace shahbaz::modules::commander {

using FailsafeReason = msg::FailsafeReason;

enum class FailsafeState : std::uint8_t {
    Normal,
    CommsLostHold,
    LandAfterTimeout,
    BaroFailureDescend,
    TofFinalLand,
    CriticalUndefined
};

struct FailsafeInput final {
    std::uint64_t now{0U};
    std::uint64_t last_heartbeat{0U};
    std::uint64_t tof_sample_time{0U};
    bool heartbeat_valid{false};
    bool takeover{false};
    bool fresh_command{false};
    bool baro_valid{true};
    bool tof_valid{true};
    bool imu_valid{true};
    bool landed{false};
    bool land_detected_valid{false};
    float tof_distance_m{0.0F};
};

struct FailsafeOutput final {
    FailsafeState state{FailsafeState::Normal};
    FailsafeReason reason{FailsafeReason::None};
    float vertical_speed_setpoint{0.0F}; // NED: positive is down; setpoint only.
    float tof_distance_m{msg::kInvalidFloat};
    bool tof_used{false};
    bool sensor_fault{false};
};

class FailsafeMachine final {
public:
    [[nodiscard]] FailsafeOutput update(const FailsafeInput& input) noexcept
    {
        const bool tof_usable = tof_sample_usable(input);

        if (critical_latched_) {
            state_ = FailsafeState::CriticalUndefined;
        } else if (!input.imu_valid) {
            // IMU failure has no approved automatic motor response in v1.
            // Latch the undefined state until disarm.
            critical_latched_ = true;
            critical_reason_ = FailsafeReason::ImuFailure;
            state_ = FailsafeState::CriticalUndefined;
        } else if (!input.baro_valid && !input.tof_valid) {
            // With both altitude references unavailable, neither the
            // barometric flight estimate nor ToF landing reference is usable.
            // v1 has no approved automatic descent or motor action for this
            // simultaneous failure; keep it explicitly undefined and latched.
            critical_latched_ = true;
            critical_reason_ = FailsafeReason::BarometerAndTofFailure;
            state_ = FailsafeState::CriticalUndefined;
        } else if (!input.baro_valid) {
            // Barometer failure is independent of the communications timer.
            // Never use stale or out-of-range ToF data.
            state_ = tof_usable
                ? FailsafeState::TofFinalLand
                : FailsafeState::BaroFailureDescend;
        } else if (
            state_ == FailsafeState::BaroFailureDescend ||
            state_ == FailsafeState::TofFinalLand) {
            // Once emergency landing has begun, do not silently cancel it
            // because the barometer recovers. ToF validity is re-evaluated
            // continuously; stale ToF returns to the descent-setpoint stage.
            state_ = tof_usable
                ? FailsafeState::TofFinalLand
                : FailsafeState::BaroFailureDescend;
        } else if (state_ == FailsafeState::LandAfterTimeout) {
            // Landing after the five-minute deadline is latched until disarm.
        } else {
            if (!comms_loss_latched_ && !input.heartbeat_valid &&
                input.now >= input.last_heartbeat &&
                (input.now - input.last_heartbeat) > kCommsLossTimeoutUs) {
                comms_loss_latched_ = true;
                hold_start_ = input.now;
            }

            if (comms_loss_latched_) {
                if (input.heartbeat_valid && input.takeover &&
                    input.fresh_command) {
                    comms_loss_latched_ = false;
                    hold_start_ = 0U;
                    state_ = FailsafeState::Normal;
                } else if (
                    input.now >= hold_start_ &&
                    (input.now - hold_start_) >= kLandingDelayUs) {
                    state_ = FailsafeState::LandAfterTimeout;
                } else {
                    state_ = FailsafeState::CommsLostHold;
                }
            } else {
                state_ = FailsafeState::Normal;
            }
        }

        FailsafeOutput output{};
        output.state = state_;
        output.sensor_fault = critical_latched_ ||
            !input.baro_valid || !input.tof_valid || !input.imu_valid;

        if (critical_latched_) {
            output.reason = critical_reason_;
        } else if (!input.imu_valid) {
            output.reason = FailsafeReason::ImuFailure;
        } else if (!input.baro_valid && !input.tof_valid) {
            output.reason = FailsafeReason::BarometerAndTofFailure;
        } else if (
            state_ == FailsafeState::BaroFailureDescend ||
            state_ == FailsafeState::TofFinalLand) {
            output.reason = FailsafeReason::BarometerFailure;
        } else if (
            state_ == FailsafeState::CommsLostHold ||
            state_ == FailsafeState::LandAfterTimeout) {
            output.reason = FailsafeReason::CommunicationsLoss;
        } else if (!input.tof_valid) {
            output.reason = FailsafeReason::TofFailure;
        }

        if (state_ == FailsafeState::BaroFailureDescend) {
            output.vertical_speed_setpoint = kEmergencyDescentMps;
        } else if (state_ == FailsafeState::TofFinalLand && tof_usable) {
            output.tof_used = true;
            output.tof_distance_m = input.tof_distance_m;
        }
        return output;
    }
    void reset() noexcept
    {
        state_ = FailsafeState::Normal;
        hold_start_ = 0U;
        comms_loss_latched_ = false;
        critical_latched_ = false;
        critical_reason_ = FailsafeReason::None;
    }

    [[nodiscard]] FailsafeState state() const noexcept { return state_; }
    [[nodiscard]] std::uint64_t hold_start() const noexcept
    {
        return hold_start_;
    }

    static constexpr std::uint64_t kCommsLossTimeoutUs = 3000000U;
    static constexpr std::uint64_t kLandingDelayUs = 300000000U;
    static constexpr std::uint64_t kTofMaxAgeUs = 250000U;
    static constexpr float kEmergencyDescentMps = 0.3F;
    static constexpr float kTofMinRangeM = 0.03F;
    static constexpr float kTofMaxRangeM = 2.0F;

private:
    [[nodiscard]] static bool tof_sample_usable(
        const FailsafeInput& input) noexcept
    {
        return input.tof_valid && input.tof_sample_time != 0U &&
            input.now >= input.tof_sample_time &&
            (input.now - input.tof_sample_time) <= kTofMaxAgeUs &&
            std::isfinite(input.tof_distance_m) &&
            input.tof_distance_m >= kTofMinRangeM &&
            input.tof_distance_m <= kTofMaxRangeM;
    }

    FailsafeState state_{FailsafeState::Normal};
    std::uint64_t hold_start_{0U};
    bool comms_loss_latched_{false};
    bool critical_latched_{false};
    FailsafeReason critical_reason_{FailsafeReason::None};
};

class Commander final {
public:
    [[nodiscard]] bool arm(
        const HealthResult& health,
        const std::uint64_t now_us) noexcept
    {
        status_.pre_flight_checks_pass = health.can_arm();
        if (!health.can_arm() || status_.failsafe || armed_.armed ||
            now_us == 0U) {
            return false;
        }

        armed_.armed = true;
        armed_.valid = true;
        armed_.timestamp = now_us;
        armed_.timestamp_sample = now_us;
        status_.arming_state = msg::ArmingState::Armed;
        status_.timestamp = now_us;
        status_.timestamp_sample = now_us;
        status_.valid = true;
        return true;
    }

    [[nodiscard]] bool request_auto_land(
        const bool explicit_request) noexcept
    {
        if (!explicit_request || !armed_.armed || status_.failsafe) {
            return false;
        }
        status_.nav_state = msg::NavState::Landing;
        return true;
    }

    [[nodiscard]] bool request_auto_takeoff(
        const bool explicit_request) noexcept
    {
        if (!explicit_request || !armed_.armed || status_.failsafe) {
            return false;
        }
        status_.nav_state = msg::NavState::AltitudeHold;
        return true;
    }

    void disarm(const std::uint64_t now_us) noexcept
    {
        if (flying_ && now_us >= flight_start_) {
            status_.flight_time_ms = static_cast<std::uint32_t>(
                (now_us - flight_start_) / 1000U);
        }
        flying_ = false;

        armed_.armed = false;
        armed_.valid = true;
        armed_.timestamp = now_us;
        armed_.timestamp_sample = now_us;
        status_.arming_state = msg::ArmingState::Disarmed;
        status_.nav_state = msg::NavState::Manual;
        status_.timestamp = now_us;
        status_.timestamp_sample = now_us;

        failsafe_.reset();
        failsafe_output_ = FailsafeOutput{};
        if (actuator_fault_clear_pending_) {
            actuator_fault_latched_ = false;
            actuator_fault_clear_pending_ = false;
            armed_.force_failsafe = false;
        }
        status_.failsafe = actuator_fault_latched_;
    }

    /** @brief Latch actuator-path faults delivered by the ActuatorOutputStatus topic. */
    void handle_actuator_output_status(
        const msg::ActuatorOutputStatus& event) noexcept
    {
        if (!event.valid) {
            return;
        }

        if (event.fault != msg::ActuatorOutputFault::None) {
            actuator_fault_latched_ = true;
            armed_.force_failsafe = true;
            status_.failsafe = true;
            status_.timestamp = event.timestamp;
            status_.timestamp_sample = event.timestamp_sample;
            status_.valid = true;
        } else {
            actuator_fault_clear_pending_ = true;
            if (!armed_.armed) {
                actuator_fault_latched_ = false;
                actuator_fault_clear_pending_ = false;
                armed_.force_failsafe = false;
                status_.failsafe = failsafe_.state() != FailsafeState::Normal;
            }
        }
    }

    void tick(const FailsafeInput& input) noexcept
    {
        if (armed_.armed) {
            failsafe_output_ = failsafe_.update(input);
        } else {
            failsafe_.reset();
            failsafe_output_ = FailsafeOutput{};
        }
        status_.failsafe =
            failsafe_output_.state != FailsafeState::Normal ||
            actuator_fault_latched_;

        if (failsafe_output_.state == FailsafeState::CommsLostHold) {
            status_.nav_state = msg::NavState::CommsLostHold;
        } else if (
            failsafe_output_.state == FailsafeState::LandAfterTimeout ||
            failsafe_output_.state == FailsafeState::BaroFailureDescend ||
            failsafe_output_.state == FailsafeState::TofFinalLand) {
            status_.nav_state = msg::NavState::Landing;
        } else if (
            failsafe_output_.state == FailsafeState::Normal &&
            status_.nav_state == msg::NavState::CommsLostHold) {
            // FailsafeMachine returns to Normal only after an accepted
            // takeover and a fresh command.
            status_.nav_state = msg::NavState::Manual;
        }

        update_flight_time(input);

        if (armed_.armed && input.land_detected_valid && input.landed &&
            status_.nav_state == msg::NavState::Landing) {
            // Disarm in the same Commander tick as confirmed landing.
            disarm(input.now);
        }

        armed_.timestamp = input.now;
        armed_.timestamp_sample = input.now;
        armed_.valid = input.now != 0U;
        status_.timestamp = input.now;
        status_.timestamp_sample = input.now;
        status_.valid = input.now != 0U;
    }

    void update_led(
        const msg::LinkStatus& link,
        const std::uint64_t now_us) noexcept
    {
        const bool link_fresh = link.valid && link.timestamp != 0U &&
            link.timestamp <= now_us &&
            (now_us - link.timestamp) <= kLedLinkMaxAgeUs;
        const bool application_link_ok =
            link_fresh && link.connected && link.heartbeat_valid;

        led_control_.timestamp = now_us;
        led_control_.timestamp_sample = link.timestamp_sample;
        led_control_.green_on = application_link_ok && !status_.failsafe;
        led_control_.red_blink = !application_link_ok || status_.failsafe;
        led_control_.valid = now_us != 0U;
    }

    [[nodiscard]] const msg::VehicleStatus& status() const noexcept
    {
        return status_;
    }

    [[nodiscard]] const msg::ActuatorArmed& armed() const noexcept
    {
        return armed_;
    }

    [[nodiscard]] const msg::LedControl& led_control() const noexcept
    {
        return led_control_;
    }

    [[nodiscard]] const FailsafeOutput& failsafe_output() const noexcept
    {
        return failsafe_output_;
    }

    [[nodiscard]] FailsafeState failsafe_state() const noexcept
    {
        return failsafe_.state();
    }

private:
    void update_flight_time(const FailsafeInput& input) noexcept
    {
        if (!armed_.armed || !input.land_detected_valid) {
            return;
        }

        if (input.landed) {
            if (flying_ && input.now >= flight_start_) {
                status_.flight_time_ms = static_cast<std::uint32_t>(
                    (input.now - flight_start_) / 1000U);
                flying_ = false;
            }
        } else if (previous_landed_) {
            // Start only on a confirmed landed -> airborne edge.
            flying_ = true;
            flight_start_ = input.now;
            status_.flight_time_ms = 0U;
        } else if (flying_ && input.now >= flight_start_) {
            status_.flight_time_ms = static_cast<std::uint32_t>(
                (input.now - flight_start_) / 1000U);
        }

        previous_landed_ = input.landed;
    }

    static constexpr std::uint64_t kLedLinkMaxAgeUs = 250000U;

    msg::VehicleStatus status_{};
    msg::ActuatorArmed armed_{};
    msg::LedControl led_control_{};
    FailsafeMachine failsafe_{};
    FailsafeOutput failsafe_output_{};
    std::uint64_t flight_start_{0U};
    bool flying_{false};
    bool previous_landed_{false};
    bool actuator_fault_latched_{false};
    bool actuator_fault_clear_pending_{false};
};

} // namespace shahbaz::modules::commander
