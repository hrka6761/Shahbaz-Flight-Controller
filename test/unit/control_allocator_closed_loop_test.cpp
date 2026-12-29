#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "shahbaz/control_allocation/Allocator.hpp"
#include "shahbaz/modules/control_allocator/ControlAllocatorModule.hpp"

namespace {
using shahbaz::control_allocation::QuadAllocator;
using shahbaz::modules::control_allocator::ControlAllocatorModule;
using shahbaz::msg::ActuatorMotors;
using shahbaz::msg::ControlAllocatorStatus;
using shahbaz::msg::VehicleThrustSetpoint;
using shahbaz::msg::VehicleTorqueSetpoint;

constexpr float kGravity = 9.80665F;
constexpr float kDt = 0.002F;
constexpr std::uint64_t kStepUs = 2000U;

struct Plant final {
    // Explicit, deliberately illustrative parameters. These are not measured
    // properties of the Shahbaz airframe or its motors.
    float mass_kg{1.2F};
    std::array<float, 3U> inertia_kg_m2{{0.020F, 0.020F, 0.040F}};
    float maximum_motor_thrust_n{1.2F * kGravity};
    float maximum_axis_torque_nm{0.80F};

    // Local NED position/velocity (down positive), body-FRD Euler angles/rates.
    float z_m{0.0F};
    float vz_m_s{0.0F};
    std::array<float, 3U> angle_rad{};
    std::array<float, 3U> rate_rad_s{};

    void step(const ActuatorMotors& motors, float dt, float external_accel_ned,
              const std::array<float, 3U>& external_torque_nm) noexcept
    {
        float sum_squared = 0.0F;
        for (float command : motors.control) {
            sum_squared += command * command;
        }
        const float vertical_projection =
            std::cos(angle_rad[0]) * std::cos(angle_rad[1]);
        const float thrust_accel =
            (maximum_motor_thrust_n / mass_kg) * sum_squared *
            vertical_projection;
        const float az_ned = kGravity - thrust_accel + external_accel_ned;
        vz_m_s += az_ned * dt;
        z_m += vz_m_s * dt;

        constexpr float damping_nm_per_rad_s = 0.025F;
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            constexpr std::array<std::array<float, 4U>, 3U> signs{{
                {{ 1.0F, -1.0F,  1.0F, -1.0F}},
                {{-1.0F, -1.0F,  1.0F,  1.0F}},
                {{ 1.0F, -1.0F, -1.0F,  1.0F}}
            }};
            float projection = 0.0F;
            for (std::size_t motor = 0U; motor < 4U; ++motor) {
                projection += signs[axis][motor] * motors.control[motor] * 0.25F;
            }
            const float applied_torque =
                projection * maximum_axis_torque_nm +
                external_torque_nm[axis] -
                damping_nm_per_rad_s * rate_rad_s[axis];
            const float angular_accel = applied_torque / inertia_kg_m2[axis];
            rate_rad_s[axis] += angular_accel * dt;
            angle_rad[axis] += rate_rad_s[axis] * dt;
        }
    }
};

TEST(ControlAllocatorClosedLoop, VerticalAndThreeAxisAttitudePlantTracksAltitude)
{
    QuadAllocator allocator;
    // 10 normalized motor-command units per second; a 2 ms step limits each
    // motor's change to 0.02 per update after initialization.
    ControlAllocatorModule allocator_module{allocator, 10.0F, 10000U};
    Plant plant{};
    // Four 2 ms samples model a fixed 8 ms actuator/ESC response delay.
    std::array<ActuatorMotors, 4U> actuator_delay{};
    // Message defaults are invalid NaNs; initialize the delayed actuator
    // history to an explicit, valid zero-command state for startup latency.
    for (auto& sample : actuator_delay) {
        sample.valid = true;
        sample.valid_mask = 0x0FU;
        for (float& command : sample.control) {
            command = 0.0F;
        }
    }
    constexpr float target_z_m = -1.0F; // One metre climb in NED.
    constexpr float altitude_kp = 4.0F;
    constexpr float altitude_kd = 3.2F;
    constexpr float attitude_kp = 8.0F;
    constexpr float attitude_kd = 2.8F;
    constexpr float maximum_commanded_accel = 3.0F;
    constexpr float maximum_torque_command = 0.35F;
    constexpr float torque_command_scale_nm = 0.80F;

    float maximum_altitude_overshoot_m = 0.0F;
    float maximum_attitude_error_rad = 0.0F;
    float maximum_motor_slew_per_step = 0.0F;
    std::array<float, 4U> previous_motor{};
    bool have_previous_motor = false;
    float steady_state_altitude_error_m = 0.0F;
    std::uint32_t steady_samples = 0U;

    for (std::uint64_t step = 0U; step < 15000U; ++step) {
        const std::uint64_t now_us = (step + 1U) * kStepUs;
        const float time_s = static_cast<float>(step) * kDt;
        const float target = time_s < 1.0F ? 0.0F : target_z_m;

        // Bounded vertical PD controller in NED. Negative acceleration is up.
        // Deterministic bounded sensor noise makes the controller consume
        // measurements rather than the exact internal Plant state.
        const float measured_z = plant.z_m +
            0.002F * std::sin(static_cast<float>(step) * 0.17F);
        const float measured_vz = plant.vz_m_s +
            0.010F * std::sin(static_cast<float>(step) * 0.31F + 0.4F);
        const float altitude_error = measured_z - target;
        const float az_command = std::clamp(
            -altitude_kp * altitude_error - altitude_kd * measured_vz,
            -maximum_commanded_accel, maximum_commanded_accel);

        // Compensate the vertical projection of the thrust vector so a small
        // attitude error does not masquerade as an altitude-control failure.
        const float projection = std::max(
            0.5F, std::cos(plant.angle_rad[0]) * std::cos(plant.angle_rad[1]));
        const float collective = std::clamp(
            0.5F * std::sqrt((1.0F - az_command / kGravity) / projection),
            0.15F, 0.85F);

        VehicleTorqueSetpoint torque{};
        torque.timestamp = now_us;
        torque.timestamp_sample = now_us;
        torque.valid = true;
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            const float measured_angle = plant.angle_rad[axis] +
                0.0005F * std::sin(static_cast<float>(step) * (0.11F + 0.03F * static_cast<float>(axis)));
            const float measured_rate = plant.rate_rad_s[axis] +
                0.002F * std::sin(static_cast<float>(step) * (0.23F + 0.02F * static_cast<float>(axis)));
            const float requested_nm =
                -attitude_kp * measured_angle - attitude_kd * measured_rate;
            torque.xyz[axis] = std::clamp(
                requested_nm / torque_command_scale_nm,
                -maximum_torque_command, maximum_torque_command);
            maximum_attitude_error_rad = std::max(
                maximum_attitude_error_rad, std::fabs(plant.angle_rad[axis]));
        }

        VehicleThrustSetpoint thrust{};
        thrust.timestamp = now_us;
        thrust.timestamp_sample = now_us;
        thrust.xyz[0] = 0.0F;
        thrust.xyz[1] = 0.0F;
        thrust.xyz[2] = -collective; // Body FRD negative-Z means upward.
        thrust.valid = true;

        ActuatorMotors motors{};
        ControlAllocatorStatus status{};
        ASSERT_TRUE(allocator_module.update(
            torque, thrust, now_us, kDt, motors, status));
        ASSERT_TRUE(motors.valid);
        ASSERT_TRUE(status.valid);
        ASSERT_EQ(motors.valid_mask, 0x0FU);
        for (float command : motors.control) {
            ASSERT_TRUE(std::isfinite(command));
            ASSERT_GE(command, 0.0F);
            ASSERT_LE(command, 1.0F);
        }

        if (have_previous_motor) {
            for (std::size_t motor = 0U; motor < 4U; ++motor) {
                maximum_motor_slew_per_step = std::max(
                    maximum_motor_slew_per_step,
                    std::fabs(motors.control[motor] - previous_motor[motor]));
            }
        }
        for (std::size_t motor = 0U; motor < 4U; ++motor) {
            previous_motor[motor] = motors.control[motor];
        }
        have_previous_motor = true;

        // A small bounded vertical gust and roll disturbance test recovery,
        // not an attempt to represent a measured environmental envelope.
        const float gust = (time_s >= 12.0F && time_s < 12.25F) ? 0.35F : 0.0F;
        const std::array<float, 3U> disturbance{{
            (time_s >= 8.0F && time_s < 8.08F) ? 0.025F : 0.0F,
            0.0F,
            (time_s >= 18.0F && time_s < 18.08F) ? -0.015F : 0.0F
        }};
        const std::size_t delay_slot = static_cast<std::size_t>(step % actuator_delay.size());
        const ActuatorMotors applied_motors = actuator_delay[delay_slot];
        actuator_delay[delay_slot] = motors;
        plant.step(applied_motors, kDt, gust, disturbance);

        if (time_s >= 1.0F && plant.z_m < target_z_m) {
            maximum_altitude_overshoot_m = std::max(
                maximum_altitude_overshoot_m, target_z_m - plant.z_m);
        }
        if (time_s >= 25.0F) {
            steady_state_altitude_error_m += std::fabs(plant.z_m - target_z_m);
            ++steady_samples;
        }
    }

    ASSERT_GT(steady_samples, 0U);
    steady_state_altitude_error_m /= static_cast<float>(steady_samples);

    // These are regression bounds for this explicit synthetic Plant only.
    // They are not flight acceptance limits or claims about a physical frame.
    EXPECT_LT(maximum_altitude_overshoot_m, 0.35F);
    EXPECT_LT(steady_state_altitude_error_m, 0.08F);
    EXPECT_LT(maximum_attitude_error_rad, 0.12F);
    EXPECT_TRUE(std::isfinite(plant.z_m));
    EXPECT_TRUE(std::isfinite(plant.vz_m_s));
    EXPECT_TRUE(std::isfinite(maximum_motor_slew_per_step));
    EXPECT_LE(maximum_motor_slew_per_step, 10.0F * kDt + 1.0e-5F);

    SUCCEED() << "Synthetic 30 s Plant metrics: max altitude overshoot="
              << maximum_altitude_overshoot_m
              << " m, mean final-5 s altitude error="
              << steady_state_altitude_error_m
              << " m, max attitude magnitude="
              << maximum_attitude_error_rad
              << " rad, final z=" << plant.z_m
              << " m, final vz=" << plant.vz_m_s << " m/s";
}

TEST(ControlAllocatorClosedLoop, InvalidOrStaleDemandCannotReusePreviousMotorCommand)
{
    QuadAllocator allocator;
    ControlAllocatorModule module{allocator, 10.0F, 1000U};

    VehicleTorqueSetpoint torque{};
    torque.timestamp = 100U;
    torque.timestamp_sample = 100U;
    torque.xyz[0] = torque.xyz[1] = torque.xyz[2] = 0.0F;
    torque.valid = true;

    VehicleThrustSetpoint thrust{};
    thrust.timestamp = 100U;
    thrust.timestamp_sample = 100U;
    thrust.xyz[0] = thrust.xyz[1] = 0.0F;
    thrust.xyz[2] = -0.5F;
    thrust.valid = true;

    ActuatorMotors motors{};
    ControlAllocatorStatus status{};
    ASSERT_TRUE(module.update(torque, thrust, 110U, 0.01F, motors, status));
    ASSERT_TRUE(motors.valid);

    // The torque sample is now older than the configured maximum age.
    EXPECT_FALSE(module.update(torque, thrust, 1200U, 0.01F, motors, status));
    EXPECT_FALSE(motors.valid);
    EXPECT_EQ(motors.valid_mask, 0U);
    EXPECT_FALSE(status.valid);
}
} // namespace
