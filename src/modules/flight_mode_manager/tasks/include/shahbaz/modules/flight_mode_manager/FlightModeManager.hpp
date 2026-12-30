/**
 * @file FlightModeManager.hpp
 * @brief Fixed-storage flight tasks and NED trajectory generation.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>

#include "messages.hpp"

namespace shahbaz::modules::flight_mode_manager {

enum class Mode : std::uint8_t {
    Inactive,
    ManualAltitude,
    Takeoff,
    Descend,
    FailsafeHold
};

struct Config final {
    float manual_deadzone{0.05F};
    float manual_max_tilt_rad{0.35F};
    float manual_yaw_rate_rad_s{0.8F};
    float manual_climb_speed_m_s{0.8F};
    float manual_descend_speed_m_s{0.35F};
    float land_speed_m_s{0.25F};
    float land_crawl_speed_m_s{0.10F};
    float land_crawl_hagl_m{0.25F};
    float takeoff_height_m{1.0F};
    float takeoff_reached_tolerance_m{0.15F};
    float takeoff_settled_speed_m_s{0.15F};

    [[nodiscard]] bool valid() const noexcept
    {
        constexpr float kHalfPi = 1.57079632679F;
        return std::isfinite(manual_deadzone) && manual_deadzone >= 0.0F &&
               manual_deadzone < 0.5F &&
               std::isfinite(manual_max_tilt_rad) &&
               manual_max_tilt_rad > 0.0F &&
               manual_max_tilt_rad < (kHalfPi - 0.01F) &&
               std::isfinite(manual_yaw_rate_rad_s) &&
               manual_yaw_rate_rad_s > 0.0F &&
               std::isfinite(manual_climb_speed_m_s) &&
               manual_climb_speed_m_s > 0.0F &&
               std::isfinite(manual_descend_speed_m_s) &&
               manual_descend_speed_m_s > 0.0F &&
               std::isfinite(land_speed_m_s) && land_speed_m_s > 0.0F &&
               std::isfinite(land_crawl_speed_m_s) &&
               land_crawl_speed_m_s > 0.0F &&
               land_crawl_speed_m_s <= land_speed_m_s &&
               std::isfinite(land_crawl_hagl_m) && land_crawl_hagl_m > 0.0F &&
               std::isfinite(takeoff_height_m) && takeoff_height_m > 0.0F &&
               std::isfinite(takeoff_reached_tolerance_m) &&
               takeoff_reached_tolerance_m > 0.0F &&
               std::isfinite(takeoff_settled_speed_m_s) &&
               takeoff_settled_speed_m_s > 0.0F;
    }
};

/** @brief One fresh control epoch; local z/vz use NED down-positive. */
struct Input final {
    msg::ManualControlSetpoint manual{};
    msg::VehicleLocalPosition position{};
    msg::VehicleLandDetected land{};
    msg::LinkStatus link{};
    msg::VehicleStatus status{};
    msg::VehicleCommand command{};
    float yaw_rad{msg::kInvalidFloat};
    std::uint64_t now_us{0U};
    bool position_fresh{false};
    bool manual_fresh{false};
    bool land_fresh{false};
    bool link_fresh{false};
    bool status_fresh{false};
    bool command_fresh{false};

    [[nodiscard]] bool position_usable() const noexcept
    {
        return position_fresh && position.valid && position.z_valid &&
               position.vz_valid && std::isfinite(position.z_m) &&
               std::isfinite(position.vz_m_s);
    }

    [[nodiscard]] bool link_healthy() const noexcept
    {
        return link_fresh && link.valid && link.connected &&
               link.heartbeat_valid && !link.awaiting_takeover &&
               link.active_client_id != 0U;
    }
};

struct ManualAltitudeTask final {
    float locked_z_m{0.0F};
    bool locked{false};

    [[nodiscard]] bool init(const Input& input) noexcept
    {
        if (!input.position_usable()) {
            return false;
        }
        locked_z_m = input.position.z_m;
        locked = true;
        return true;
    }

    [[nodiscard]] msg::TrajectorySetpoint update(
        const Input& input, const Config& config) noexcept
    {
        msg::TrajectorySetpoint output{};
        if (!input.position_usable() || !std::isfinite(input.yaw_rad)) {
            return output;
        }

        // Do not replay a cached stick command after loss of link. Neutral axes
        // produce a local altitude hold until Commander publishes CommsLostHold.
        float roll = 0.0F;
        float pitch = 0.0F;
        float yaw = 0.0F;
        float throttle = 0.5F;
        if (input.link_healthy() && input.manual_fresh && input.manual.valid &&
            std::isfinite(input.manual.roll) &&
            std::isfinite(input.manual.pitch) &&
            std::isfinite(input.manual.yaw) &&
            std::isfinite(input.manual.throttle) &&
            input.manual.roll >= -1.0F && input.manual.roll <= 1.0F &&
            input.manual.pitch >= -1.0F && input.manual.pitch <= 1.0F &&
            input.manual.yaw >= -1.0F && input.manual.yaw <= 1.0F &&
            input.manual.throttle >= 0.0F && input.manual.throttle <= 1.0F) {
            roll = input.manual.roll;
            pitch = input.manual.pitch;
            yaw = input.manual.yaw;
            throttle = input.manual.throttle;
        }

        output.timestamp = input.now_us;
        output.timestamp_sample = input.position.timestamp_sample;
        output.yaw_rad = input.yaw_rad;
        output.yawspeed_rad_s = yaw * config.manual_yaw_rate_rad_s;
        output.tilt_x_rad = roll * config.manual_max_tilt_rad;
        output.tilt_y_rad = pitch * config.manual_max_tilt_rad;

        const float altitude_stick = throttle - 0.5F;
        if (input.land_fresh && input.land.valid && input.land.landed) {
            locked_z_m = input.position.z_m;
            locked = true;
            output.z_m = locked_z_m;
            output.vz_m_s = msg::kInvalidFloat;
        } else if (std::fabs(altitude_stick) <= config.manual_deadzone) {
            if (!locked) {
                // Capture altitude once, on release; do not chase measured z.
                locked_z_m = input.position.z_m;
                locked = true;
            }
            output.z_m = locked_z_m;
            output.vz_m_s = msg::kInvalidFloat;
        } else {
            locked = false;
            output.z_m = msg::kInvalidFloat;
            if (altitude_stick > 0.0F) {
                output.vz_m_s = -altitude_stick * 2.0F *
                                config.manual_climb_speed_m_s;
            } else {
                float descent_speed = -altitude_stick * 2.0F *
                                      config.manual_descend_speed_m_s;
                if (input.position.hagl_valid &&
                    std::isfinite(input.position.hagl_m) &&
                    input.position.hagl_m >= 0.0F &&
                    input.position.hagl_m <= config.land_crawl_hagl_m) {
                    descent_speed = std::min(
                        descent_speed, config.land_crawl_speed_m_s);
                }
                output.vz_m_s = descent_speed;
            }
        }
        output.valid = true;
        return output;
    }
};

struct TakeoffTask final {
    float target_z_m{0.0F};
    float target_yaw_rad{0.0F};

    [[nodiscard]] bool init(
        const Input& input, const float target_height_m) noexcept
    {
        if (!input.position_usable() || !std::isfinite(target_height_m) ||
            target_height_m <= 0.0F) {
            return false;
        }
        target_z_m = input.position.z_m - target_height_m;
        target_yaw_rad = input.yaw_rad;
        return std::isfinite(target_z_m);
    }

    [[nodiscard]] bool reached(
        const Input& input, const Config& config) const noexcept
    {
        return input.position_usable() &&
               input.position.z_m <= target_z_m + config.takeoff_reached_tolerance_m &&
               std::fabs(input.position.vz_m_s) <= config.takeoff_settled_speed_m_s;
    }

    [[nodiscard]] msg::TrajectorySetpoint update(const Input& input) const noexcept
    {
        msg::TrajectorySetpoint output{};
        if (!input.position_usable() || !std::isfinite(input.yaw_rad)) {
            return output;
        }
        output.timestamp = input.now_us;
        output.timestamp_sample = input.position.timestamp_sample;
        output.z_m = target_z_m;
        output.vz_m_s = msg::kInvalidFloat;
        output.yaw_rad = target_yaw_rad;
        output.yawspeed_rad_s = 0.0F;
        output.tilt_x_rad = 0.0F;
        output.tilt_y_rad = 0.0F;
        output.valid = true;
        return output;
    }
};

struct DescendTask final {
    float yaw_hold_rad{0.0F};

    [[nodiscard]] bool init(const Input& input) noexcept
    {
        if (!input.position_usable() || !std::isfinite(input.yaw_rad)) {
            return false;
        }
        yaw_hold_rad = input.yaw_rad;
        return true;
    }

    [[nodiscard]] msg::TrajectorySetpoint update(
        const Input& input, const Config& config,
        bool& landing_complete) const noexcept
    {
        msg::TrajectorySetpoint output{};
        landing_complete = false;
        if (!input.position_usable() || !std::isfinite(input.yaw_rad)) {
            return output;
        }
        output.timestamp = input.now_us;
        output.timestamp_sample = input.position.timestamp_sample;
        output.yaw_rad = yaw_hold_rad;
        output.yawspeed_rad_s = 0.0F;
        output.tilt_x_rad = 0.0F;
        output.tilt_y_rad = 0.0F;
        if (input.land_fresh && input.land.valid && input.land.landed) {
            output.z_m = input.position.z_m;
            output.vz_m_s = msg::kInvalidFloat;
            landing_complete = true;
        } else {
            output.z_m = msg::kInvalidFloat;
            output.vz_m_s = config.land_speed_m_s;
            if (input.position.hagl_valid &&
                std::isfinite(input.position.hagl_m) &&
                input.position.hagl_m >= 0.0F &&
                input.position.hagl_m <= config.land_crawl_hagl_m) {
                output.vz_m_s = config.land_crawl_speed_m_s;
            }
        }
        output.valid = true;
        return output;
    }
};

struct FailsafeHoldTask final {
    float hold_z_m{0.0F};
    float hold_yaw_rad{0.0F};

    [[nodiscard]] bool init(const Input& input) noexcept
    {
        if (!input.position_usable()) {
            return false;
        }
        hold_z_m = input.position.z_m;
        hold_yaw_rad = input.yaw_rad;
        return true;
    }

    [[nodiscard]] msg::TrajectorySetpoint update(const Input& input) const noexcept
    {
        msg::TrajectorySetpoint output{};
        if (!input.position_usable() || !std::isfinite(input.yaw_rad)) {
            return output;
        }
        output.timestamp = input.now_us;
        output.timestamp_sample = input.position.timestamp_sample;
        output.z_m = hold_z_m;
        output.vz_m_s = msg::kInvalidFloat;
        output.yaw_rad = hold_yaw_rad;
        output.yawspeed_rad_s = 0.0F;
        output.tilt_x_rad = 0.0F;
        output.tilt_y_rad = 0.0F;
        output.valid = true;
        return output;
    }
};

union TaskUnion final {
    ManualAltitudeTask manual;
    TakeoffTask takeoff;
    DescendTask descend;
    FailsafeHoldTask failsafe;
    TaskUnion() noexcept {}
    ~TaskUnion() noexcept {}
};

static_assert(std::is_trivially_destructible<ManualAltitudeTask>::value,
              "Flight tasks must not own heap resources");
static_assert(std::is_trivially_destructible<TakeoffTask>::value,
              "Flight tasks must not own heap resources");
static_assert(std::is_trivially_destructible<DescendTask>::value,
              "Flight tasks must not own heap resources");
static_assert(std::is_trivially_destructible<FailsafeHoldTask>::value,
              "Flight tasks must not own heap resources");
static_assert(sizeof(TaskUnion) <= 64U,
              "Flight task union must remain a small fixed-size object");

/**
 * @brief Fixed-union task manager. Commander owns arming and failsafe timing.
 *
 * Commander changes nav_state to CommsLostHold after the 3 s heartbeat timeout
 * and to Landing after its 5 min hold. This manager maps those states to
 * FailsafeHold and Descend; it does not duplicate those timers.
 */
class FlightModeManager final {
public:
    explicit FlightModeManager(const Config& config = {}) noexcept
        : config_(config), valid_config_(config_.valid())
    {
    }

    FlightModeManager(const FlightModeManager&) = delete;
    FlightModeManager& operator=(const FlightModeManager&) = delete;
    ~FlightModeManager() { destroy_active(); }

    [[nodiscard]] bool valid_config() const noexcept { return valid_config_; }
    [[nodiscard]] Mode mode() const noexcept { return mode_; }
    [[nodiscard]] bool landing_complete() const noexcept { return landing_complete_; }
    [[nodiscard]] static constexpr std::size_t task_storage_size() noexcept
    {
        return sizeof(TaskUnion);
    }

    [[nodiscard]] bool select(const Mode requested, const Input& input) noexcept
    {
        if (!valid_config_ || !input.position_usable() ||
            !std::isfinite(input.yaw_rad)) {
            reset();
            return false;
        }
        switch (requested) {
        case Mode::Inactive:
            reset();
            return true;
        case Mode::ManualAltitude: {
            ManualAltitudeTask candidate{};
            if (!candidate.init(input)) { reset(); return false; }
            destroy_active();
            new (&tasks_.manual) ManualAltitudeTask(candidate);
            mode_ = requested;
            landing_complete_ = false;
            return true;
        }
        case Mode::Takeoff: {
            float height = config_.takeoff_height_m;
            if (input.command_fresh && input.command.valid &&
                input.command.command == msg::VehicleCommandId::Takeoff &&
                std::isfinite(input.command.param[0U]) &&
                input.command.param[0U] > 0.0F) {
                height = input.command.param[0U];
            }
            TakeoffTask candidate{};
            if (!candidate.init(input, height)) { reset(); return false; }
            destroy_active();
            new (&tasks_.takeoff) TakeoffTask(candidate);
            mode_ = requested;
            landing_complete_ = false;
            return true;
        }
        case Mode::Descend: {
            DescendTask candidate{};
            if (!candidate.init(input)) { reset(); return false; }
            destroy_active();
            new (&tasks_.descend) DescendTask(candidate);
            mode_ = requested;
            landing_complete_ = false;
            return true;
        }
        case Mode::FailsafeHold: {
            FailsafeHoldTask candidate{};
            if (!candidate.init(input)) { reset(); return false; }
            destroy_active();
            new (&tasks_.failsafe) FailsafeHoldTask(candidate);
            mode_ = requested;
            landing_complete_ = false;
            return true;
        }
        }
        reset();
        return false;
    }

    [[nodiscard]] msg::TrajectorySetpoint update(const Input& input) noexcept
    {
        if (!valid_config_ || !input.status_fresh ||
            input.status.arming_state != msg::ArmingState::Armed ||
            !input.position_usable() || !std::isfinite(input.yaw_rad)) {
            reset();
            return {};
        }

        // If Commander reports a fault for which v1 has no defined
        // navigation response (for example an IMU failure), do not continue
        // executing cached/manual tasks. Only the explicit communications
        // hold and landing states have defined controller trajectories.
        if (input.status.failsafe &&
            input.status.nav_state != msg::NavState::CommsLostHold &&
            input.status.nav_state != msg::NavState::Landing) {
            reset();
            return {};
        }

        // Commander is the authority for the 3 s and 5 min failsafe timers.
        if (input.status.nav_state == msg::NavState::CommsLostHold &&
            input.status.failsafe) {
            if (mode_ != Mode::FailsafeHold &&
                !select(Mode::FailsafeHold, input)) { return {}; }
        } else if (input.status.nav_state == msg::NavState::Landing) {
            if (mode_ != Mode::Descend && !select(Mode::Descend, input)) {
                return {};
            }
        } else if (mode_ == Mode::FailsafeHold) {
            if (!input.link_healthy() || !input.manual_fresh ||
                !input.manual.valid) {
                return tasks_.failsafe.update(input);
            }
            if (!select(Mode::ManualAltitude, input)) { return {}; }
        }

        if (input.command_fresh && input.command.valid &&
            input.link_healthy() && !input.status.failsafe &&
            input.status.nav_state != msg::NavState::Landing &&
            input.link.active_client_id != 0U &&
            input.command.source_client_id == input.link.active_client_id &&
            (!have_last_command_sequence_ ||
             sequence_is_newer(input.command.sequence, last_command_sequence_))) {
            last_command_sequence_ = input.command.sequence;
            have_last_command_sequence_ = true;
            if (input.command.command == msg::VehicleCommandId::Takeoff) {
                if (!select(Mode::Takeoff, input)) { return {}; }
            } else if (input.command.command == msg::VehicleCommandId::Land) {
                if (!select(Mode::Descend, input)) { return {}; }
            }
        }

        switch (mode_) {
        case Mode::Inactive:
            // During the initial 3 s heartbeat grace period, neutralize stale
            // stick input but keep an altitude hold. Commander later publishes
            // CommsLostHold, which changes the active task to FailsafeHold.
            if (!select(Mode::ManualAltitude, input)) { return {}; }
            return tasks_.manual.update(input, config_);
        case Mode::ManualAltitude:
            return tasks_.manual.update(input, config_);
        case Mode::Takeoff: {
            const msg::TrajectorySetpoint output = tasks_.takeoff.update(input);
            if (!output.valid) { return {}; }
            if (tasks_.takeoff.reached(input, config_)) {
                if (!select(Mode::ManualAltitude, input)) { return {}; }
                return tasks_.manual.update(input, config_);
            }
            return output;
        }
        case Mode::Descend:
            return tasks_.descend.update(input, config_, landing_complete_);
        case Mode::FailsafeHold:
            return tasks_.failsafe.update(input);
        }
        return {};
    }

    void reset() noexcept
    {
        destroy_active();
        landing_complete_ = false;
        have_last_command_sequence_ = false;
        last_command_sequence_ = 0U;
    }

private:
    [[nodiscard]] static bool sequence_is_newer(
        const std::uint32_t candidate,
        const std::uint32_t previous) noexcept
    {
        const std::uint32_t delta = candidate - previous;
        return delta != 0U && delta < 0x80000000U;
    }

    void destroy_active() noexcept
    {
        switch (mode_) {
        case Mode::ManualAltitude: tasks_.manual.~ManualAltitudeTask(); break;
        case Mode::Takeoff: tasks_.takeoff.~TakeoffTask(); break;
        case Mode::Descend: tasks_.descend.~DescendTask(); break;
        case Mode::FailsafeHold: tasks_.failsafe.~FailsafeHoldTask(); break;
        case Mode::Inactive: break;
        }
        mode_ = Mode::Inactive;
    }

    Config config_{};
    TaskUnion tasks_{};
    Mode mode_{Mode::Inactive};
    bool valid_config_{false};
    bool landing_complete_{false};
    bool have_last_command_sequence_{false};
    std::uint32_t last_command_sequence_{0U};
};

} // namespace shahbaz::modules::flight_mode_manager
