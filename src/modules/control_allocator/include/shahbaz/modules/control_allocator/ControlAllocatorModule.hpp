/**
 * @file ControlAllocatorModule.hpp
 * @brief Validated message wrapper, motor slew limiting and allocator status.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/control_allocation/Allocator.hpp"

namespace shahbaz::modules::control_allocator {

class ControlAllocatorModule final {
public:
    ControlAllocatorModule(const control_allocation::QuadAllocator& allocator,
                           float slew_per_s = 10.0F,
                           std::uint64_t max_age = 20000U) noexcept
        : allocator_(allocator), slew_(slew_per_s), max_age_(max_age)
    {
    }

    /** @brief Clear slew history whenever the actuator path is disarmed or invalid. */
    void reset() noexcept
    {
        previous_.fill(0.0F);
        initialized_ = false;
    }

    [[nodiscard]] bool update(
        const msg::VehicleTorqueSetpoint& torque,
        const msg::VehicleThrustSetpoint& thrust,
        std::uint64_t now,
        float dt_s,
        msg::ActuatorMotors& motors,
        msg::ControlAllocatorStatus& status) noexcept
    {
        // Outputs are fail-safe by default on every rejected input or calculation.
        motors = msg::ActuatorMotors{};
        status = msg::ControlAllocatorStatus{};

        if (!allocator_.configured() ||
            !torque.valid || !thrust.valid ||
            !std::isfinite(slew_) || slew_ <= 0.0F ||
            !std::isfinite(dt_s) || dt_s <= 0.0F ||
            now < torque.timestamp_sample ||
            now < thrust.timestamp_sample ||
            (torque.timestamp != 0U && now < torque.timestamp) ||
            (thrust.timestamp != 0U && now < thrust.timestamp) ||
            now - torque.timestamp_sample > max_age_ ||
            now - thrust.timestamp_sample > max_age_ ||
            !std::isfinite(torque.xyz[0]) ||
            !std::isfinite(torque.xyz[1]) ||
            !std::isfinite(torque.xyz[2]) ||
            !std::isfinite(thrust.xyz[0]) ||
            !std::isfinite(thrust.xyz[1]) ||
            !std::isfinite(thrust.xyz[2])) {
            return false;
        }

        const std::uint64_t sample_delta =
            torque.timestamp_sample > thrust.timestamp_sample
                ? torque.timestamp_sample - thrust.timestamp_sample
                : thrust.timestamp_sample - torque.timestamp_sample;
        if (sample_delta > max_age_) {
            return false;
        }

        // v1 quad thrust is vertical only: +z is Down, so upward thrust is -z.
        // Do not silently discard an unsupported lateral or reverse-thrust request.
        constexpr float kZeroAxisTolerance = 1.0e-6F;
        if (std::fabs(thrust.xyz[0]) > kZeroAxisTolerance ||
            std::fabs(thrust.xyz[1]) > kZeroAxisTolerance ||
            thrust.xyz[2] > 0.0F || thrust.xyz[2] < -1.0F) {
            return false;
        }

        const control_allocation::ControlDemand demand{
            torque.xyz[0], torque.xyz[1], torque.xyz[2], -thrust.xyz[2]
        };
        const auto allocation = allocator_.allocate(demand);
        if (!allocation.valid) {
            return false;
        }

        const double max_step =
            static_cast<double>(slew_) * static_cast<double>(dt_s);
        bool slew_limited = false;
        double motor_sum = 0.0;

        for (std::size_t motor = 0U; motor < 4U; ++motor) {
            const double target = std::clamp(
                static_cast<double>(allocation.motor[motor]), 0.0, 1.0);
            const double value = initialized_
                ? std::clamp(target,
                             static_cast<double>(previous_[motor]) - max_step,
                             static_cast<double>(previous_[motor]) + max_step)
                : target;
            slew_limited = slew_limited || (value != target);
            previous_[motor] = static_cast<float>(value);
            motors.control[motor] = previous_[motor];
            motor_sum += value;
        }

        initialized_ = true;
        motors.timestamp = now;
        motors.timestamp_sample = std::min(
            torque.timestamp_sample, thrust.timestamp_sample);
        motors.valid_mask = 0x0FU;
        motors.valid = true;

        status.timestamp = now;
        status.timestamp_sample = motors.timestamp_sample;
        status.saturation_flags =
            (allocation.saturation_positive[0] || allocation.saturation_negative[0] ? 1U : 0U) |
            (allocation.saturation_positive[1] || allocation.saturation_negative[1] ? 2U : 0U) |
            (allocation.saturation_positive[2] || allocation.saturation_negative[2] ? 4U : 0U) |
            (allocation.saturation_positive[3] || allocation.saturation_negative[3] ? 8U : 0U);
        status.limiting_reason = mapReason(
            slew_limited ? control_allocation::AllocationLimitReason::MotorLimit
                         : allocation.limiting_reason);
        status.limiting_scale = allocation.limiting_scale;
        // Report the mean command actually sent after motor slew limiting,
        // not the pre-slew collective request.
        status.achieved_thrust = static_cast<float>(motor_sum * 0.25);
        status.valid = true;
        return true;
    }

private:
    [[nodiscard]] static msg::ControlLimitReason mapReason(
        control_allocation::AllocationLimitReason reason) noexcept
    {
        using Source = control_allocation::AllocationLimitReason;
        switch (reason) {
        case Source::None: return msg::ControlLimitReason::None;
        case Source::RollPitchPriority: return msg::ControlLimitReason::RollPitchPriority;
        case Source::YawLimit: return msg::ControlLimitReason::YawLimit;
        case Source::ThrustLimit: return msg::ControlLimitReason::ThrustLimit;
        case Source::MotorLimit: return msg::ControlLimitReason::MotorLimit;
        case Source::InvalidInput:
        case Source::InvalidMatrix:
            return msg::ControlLimitReason::InvalidInput;
        }
        return msg::ControlLimitReason::InvalidInput;
    }

    const control_allocation::QuadAllocator& allocator_;
    float slew_;
    std::uint64_t max_age_;
    std::array<float, 4> previous_{};
    bool initialized_{false};
};

} // namespace shahbaz::modules::control_allocator
