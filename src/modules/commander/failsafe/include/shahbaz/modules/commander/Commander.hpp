/** @file Commander.hpp @brief Arming, flight timer and explicit failsafe outputs. */
#pragma once
#include <cstdint>
#include "messages.hpp"
#include "shahbaz/modules/commander/HealthChecks.hpp"
namespace shahbaz::modules::commander {
enum class FailsafeState : std::uint8_t { Normal, CommsLostHold, LandAfterTimeout, BaroFailureDescend, TofFinalLand, CriticalUndefined };
struct FailsafeInput final {
    std::uint64_t now{0}, last_heartbeat{0}, tof_sample_time{0};
    bool heartbeat_valid{false}, takeover{false}, fresh_command{false};
    bool baro_valid{true}, tof_valid{true}, imu_valid{true}, landed{false};
    float tof_distance_m{0};
};
struct FailsafeOutput final {
    FailsafeState state{FailsafeState::Normal};
    float vertical_speed_setpoint{0}; // NED: positive is down; setpoint only, not a speed guarantee.
    bool tof_used{false}, sensor_fault{false};
};
class FailsafeMachine final {
public:
    [[nodiscard]] FailsafeOutput update(const FailsafeInput& i) noexcept {
        if (!i.imu_valid) state_ = FailsafeState::CriticalUndefined;
        else if (!i.baro_valid && !i.tof_valid) state_ = FailsafeState::CriticalUndefined;
        else if (!i.baro_valid) {
            if (state_ != FailsafeState::TofFinalLand) state_ = FailsafeState::BaroFailureDescend;
            if (i.tof_valid && i.now >= i.tof_sample_time && i.now - i.tof_sample_time <= 250000U &&
                i.tof_distance_m >= 0.03F && i.tof_distance_m <= 2.0F) state_ = FailsafeState::TofFinalLand;
        } else if (state_ == FailsafeState::Normal) {
            if (!i.heartbeat_valid && i.now >= i.last_heartbeat && i.now - i.last_heartbeat > 3000000U) {
                state_ = FailsafeState::CommsLostHold; hold_start_ = i.now;
            }
        } else if (state_ == FailsafeState::CommsLostHold) {
            if (i.heartbeat_valid && i.takeover && i.fresh_command) state_ = FailsafeState::Normal;
            else if (i.now >= hold_start_ && i.now - hold_start_ >= 300000000U) state_ = FailsafeState::LandAfterTimeout;
        }
        FailsafeOutput out{}; out.state = state_;
        out.sensor_fault = !i.baro_valid || !i.tof_valid || !i.imu_valid;
        out.tof_used = state_ == FailsafeState::TofFinalLand && i.tof_valid && i.now >= i.tof_sample_time && i.now-i.tof_sample_time <= 250000U && i.tof_distance_m >= 0.03F && i.tof_distance_m <= 2.0F;
        if (state_ == FailsafeState::BaroFailureDescend) out.vertical_speed_setpoint = 0.3F;
        if (state_ == FailsafeState::TofFinalLand && !i.landed) out.vertical_speed_setpoint = 0.3F;
        return out;
    }
    [[nodiscard]] FailsafeState state() const noexcept { return state_; }
    [[nodiscard]] std::uint64_t hold_start() const noexcept { return hold_start_; }
private: FailsafeState state_{FailsafeState::Normal}; std::uint64_t hold_start_{0};
};
class Commander final {
public:
    bool arm(const HealthResult& h, std::uint64_t now) noexcept {
        status_.pre_flight_checks_pass = h.can_arm(); if (!h.can_arm() || status_.failsafe) return false;
        armed_.armed=true; armed_.valid=true; armed_.timestamp=now; status_.arming_state=msg::ArmingState::Armed; status_.timestamp=now; status_.valid=true; return true;
    }
    bool request_auto_land(bool explicit_request) noexcept { if (!explicit_request || !armed_.armed) return false; status_.nav_state=msg::NavState::Landing; return true; }
    bool request_auto_takeoff(bool explicit_request) noexcept { if (!explicit_request || !armed_.armed || status_.failsafe) return false; status_.nav_state=msg::NavState::Manual; return true; }
    void disarm(std::uint64_t now) noexcept { armed_.armed=false; armed_.valid=true; armed_.timestamp=now; status_.arming_state=msg::ArmingState::Disarmed; status_.timestamp=now; if (actuator_fault_clear_pending_) { actuator_fault_latched_=false; actuator_fault_clear_pending_=false; armed_.force_failsafe=false; status_.failsafe=failsafe_.state()!=FailsafeState::Normal; } }
    /** @brief Latch actuator-path faults delivered by the ActuatorOutputStatus topic. */
    void handle_actuator_output_status(const msg::ActuatorOutputStatus& event) noexcept {
        if (!event.valid) return;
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
    void tick(const FailsafeInput& i) noexcept {
        const auto f=failsafe_.update(i); status_.failsafe=f.state!=FailsafeState::Normal || actuator_fault_latched_;
        if(f.state==FailsafeState::CommsLostHold) status_.nav_state=msg::NavState::CommsLostHold;
        if(f.state==FailsafeState::LandAfterTimeout||f.state==FailsafeState::BaroFailureDescend||f.state==FailsafeState::TofFinalLand) status_.nav_state=msg::NavState::Landing;
        // A successful explicit takeover returns navigation to manual control.
        if(f.state==FailsafeState::Normal && status_.nav_state==msg::NavState::CommsLostHold) status_.nav_state=msg::NavState::Manual;
        if(armed_.armed){if(i.landed){if(flying_){status_.flight_time_ms=static_cast<std::uint32_t>((i.now-flight_start_)/1000U);flying_=false;}if(status_.nav_state==msg::NavState::Landing)disarm(i.now);}else if(!flying_){flying_=true;flight_start_=i.now;status_.flight_time_ms=0;}else status_.flight_time_ms=static_cast<std::uint32_t>((i.now-flight_start_)/1000U);}
        status_.timestamp=i.now;status_.timestamp_sample=i.now;status_.valid=true;
    }
    [[nodiscard]] const msg::VehicleStatus& status() const noexcept{return status_;}
    [[nodiscard]] const msg::ActuatorArmed& armed() const noexcept{return armed_;}
    [[nodiscard]] FailsafeState failsafe_state() const noexcept{return failsafe_.state();}
private: msg::VehicleStatus status_{};msg::ActuatorArmed armed_{};FailsafeMachine failsafe_{};std::uint64_t flight_start_{0};bool flying_{false};bool actuator_fault_latched_{false};bool actuator_fault_clear_pending_{false};
};
} // namespace shahbaz::modules::commander
