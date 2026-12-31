#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

#include "messages.hpp"
#include "shahbaz/control_allocation/Allocator.hpp"
#include "shahbaz/math/Quaternion.hpp"
#include "shahbaz/modules/control_allocator/ControlAllocatorModule.hpp"
#include "shahbaz/modules/ekf/EkfEstimator.hpp"
#include "shahbaz/modules/flight_mode_manager/FlightModeManager.hpp"
#include "shahbaz/modules/mc_att_control/AttitudeControl.hpp"
#include "shahbaz/modules/mc_pos_control/PositionControl.hpp"
#include "shahbaz/modules/mc_rate_control/RateControlModule.hpp"

namespace {
using shahbaz::math::Quatf;
using shahbaz::math::Vector3f;
using shahbaz::msg::ActuatorMotors;
using shahbaz::msg::ControlAllocatorStatus;
using shahbaz::msg::DistanceSensor;
using shahbaz::msg::LinkStatus;
using shahbaz::msg::ManualControlSetpoint;
using shahbaz::msg::SensorCombined;
using shahbaz::msg::VehicleAirData;
using shahbaz::msg::VehicleAttitude;
using shahbaz::msg::VehicleAttitudeSetpoint;
using shahbaz::msg::VehicleLandDetected;
using shahbaz::msg::VehicleLocalPosition;
using shahbaz::msg::VehicleRatesSetpoint;
using shahbaz::msg::VehicleStatus;
using shahbaz::msg::VehicleThrustSetpoint;
using shahbaz::msg::VehicleTorqueSetpoint;
using shahbaz::modules::control_allocator::ControlAllocatorModule;
using shahbaz::modules::ekf::EkfEstimator;
using shahbaz::modules::flight_mode_manager::FlightModeManager;
using shahbaz::modules::flight_mode_manager::Input;
using shahbaz::modules::mc_att_control::AttitudeControl;
using shahbaz::modules::mc_pos_control::PositionControl;
using shahbaz::modules::mc_rate_control::RateControlConfig;
using shahbaz::modules::mc_rate_control::RateControlCore;
using shahbaz::control_allocation::QuadAllocator;

constexpr float kGravity = 9.80665F;
constexpr float kDt = 0.004F;
constexpr std::uint64_t kStepUs = 4000U;

struct VerticalAttitudePlant final {
    float z_m{0.0F};             // NED down-positive.
    float vz_m_s{0.0F};
    std::array<float, 3U> angle_rad{};
    std::array<float, 3U> rate_rad_s{};
    std::array<float, 4U> last_motor{};
    float mass_kg{1.2F};
    std::array<float, 3U> inertia_kg_m2{{0.020F, 0.020F, 0.040F}};
    float maximum_axis_torque_nm{0.80F};

    [[nodiscard]] Quatf attitude() const noexcept
    {
        Quatf q = Quatf::from_euler(
            angle_rad[0U], angle_rad[1U], angle_rad[2U]);
        (void)q.normalize();
        return q;
    }

    [[nodiscard]] Vector3f specific_force_body() const noexcept
    {
        float sum_squared = 0.0F;
        for (const float command : last_motor) {
            sum_squared += command * command;
        }
        const float thrust_accel = kGravity * sum_squared;
        const float roll = angle_rad[0U];
        const float pitch = angle_rad[1U];
        const Vector3f force_ned{
            thrust_accel * std::sin(pitch),
            -thrust_accel * std::sin(roll) * std::cos(pitch),
            -thrust_accel * std::cos(roll) * std::cos(pitch)};
        return attitude().conjugate().rotate(force_ned);
    }

    void step(
        const ActuatorMotors& motors,
        const float external_vertical_accel_ned,
        const std::array<float, 3U>& external_torque_nm) noexcept
    {
        float sum_squared = 0.0F;
        for (std::size_t motor = 0U; motor < 4U; ++motor) {
            last_motor[motor] = motors.control[motor];
            sum_squared += motors.control[motor] * motors.control[motor];
        }
        const float thrust_accel = (kGravity * 1.0F) * sum_squared;
        const float vertical_projection =
            std::cos(angle_rad[0U]) * std::cos(angle_rad[1U]);
        const float az_ned =
            kGravity - thrust_accel * vertical_projection +
            external_vertical_accel_ned;
        vz_m_s += az_ned * kDt;
        z_m += vz_m_s * kDt;

        constexpr std::array<std::array<float, 4U>, 3U> signs{{
            {{ 1.0F, -1.0F,  1.0F, -1.0F}},
            {{-1.0F, -1.0F,  1.0F,  1.0F}},
            {{ 1.0F, -1.0F, -1.0F,  1.0F}}
        }};
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            float projection = 0.0F;
            for (std::size_t motor = 0U; motor < 4U; ++motor) {
                projection += signs[axis][motor] * motors.control[motor] * 0.25F;
            }
            const float torque =
                projection * maximum_axis_torque_nm + external_torque_nm[axis] -
                0.025F * rate_rad_s[axis];
            rate_rad_s[axis] += torque / inertia_kg_m2[axis] * kDt;
            angle_rad[axis] += rate_rad_s[axis] * kDt;
        }
    }
};

SensorCombined make_imu(
    const VerticalAttitudePlant& plant,
    const std::uint64_t now_us,
    const std::uint64_t step) noexcept
{
    SensorCombined sample{};
    const Vector3f force = plant.specific_force_body();
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
        const float phase = static_cast<float>(step) *
            (0.13F + 0.03F * static_cast<float>(axis));
        const float gyro_noise = 0.0005F * std::sin(phase);
        const float accel_noise = 0.004F * std::sin(phase + 0.7F);
        sample.gyro_rad[axis] = plant.rate_rad_s[axis] + gyro_noise;
        const float specific_force = axis == 0U ? force.x :
            (axis == 1U ? force.y : force.z);
        sample.accel_m_s2[axis] = specific_force + accel_noise;
        sample.delta_angle_rad[axis] = sample.gyro_rad[axis] * kDt;
        sample.delta_velocity_m_s[axis] = sample.accel_m_s2[axis] * kDt;
    }
    sample.timestamp = now_us;
    sample.timestamp_sample = now_us;
    sample.gyro_integral_dt_s = kDt;
    sample.accel_integral_dt_s = kDt;
    sample.valid_flags = 0x03U;
    sample.valid = true;
    return sample;
}

VehicleAirData make_baro(
    const VerticalAttitudePlant& plant,
    const std::uint64_t now_us,
    const std::uint64_t step) noexcept
{
    VehicleAirData sample{};
    sample.timestamp = now_us;
    sample.timestamp_sample = now_us;
    sample.baro_alt_rel_m =
        -plant.z_m + 0.002F * std::sin(static_cast<float>(step) * 0.07F);
    sample.pressure_pa = 101325.0F;
    sample.temperature_c = 25.0F;
    sample.valid = true;
    return sample;
}

VehicleLandDetected make_land(
    const std::uint64_t now_us, const bool landed) noexcept
{
    VehicleLandDetected land{};
    land.timestamp = now_us;
    land.timestamp_sample = now_us;
    land.ground_contact = landed;
    land.landed = landed;
    land.valid = true;
    return land;
}

TEST(FlightControlClosedLoopIntegration, RunsEkfFmmPositionAttitudeRateAllocatorAndPlantForThirtySeconds)
{
    // This test uses the real Host-testable production cores in the same order
    // as the flight stack. Only the sensors, rigid-body Plant and ESC delay are
    // synthetic; no production controller is replaced with a test-only PID.
    EkfEstimator estimator{};
    FlightModeManager flight_mode_manager{};
    PositionControl position_control{};
    AttitudeControl attitude_control{};

    RateControlConfig rate_config{};
    rate_config.controller.kp = {0.20F, 0.20F, 0.12F};
    rate_config.controller.ki = {0.01F, 0.01F, 0.006F};
    rate_config.controller.kd = {0.001F, 0.001F, 0.0008F};
    rate_config.controller.kff = {0.0F, 0.0F, 0.0F};
    rate_config.controller.max_rate_error = 5.0F;
    rate_config.controller.max_torque = 0.35F;
    RateControlCore rate_control{rate_config};
    ASSERT_TRUE(rate_control.valid_config());

    QuadAllocator allocator;
    ControlAllocatorModule control_allocator{allocator, 10.0F, 10000U};
    VerticalAttitudePlant plant{};

    // 8 ms command/ESC delay at 250 Hz. Initialize history to explicit zeros;
    // default ActuatorMotors members are invalid NaNs by design.
    std::array<ActuatorMotors, 2U> delay{};
    for (auto& sample : delay) {
        sample.valid = true;
        sample.valid_mask = 0x0FU;
        for (float& command : sample.control) command = 0.0F;
    }

    ControlAllocatorStatus allocation{};
    allocation.valid = true;
    allocation.limiting_scale = 1.0F;
    allocation.achieved_thrust = 0.5F;

    float captured_hold_z = 0.0F;
    bool have_hold_target = false;
    float mean_final_altitude_error = 0.0F;
    float maximum_final_altitude_error = 0.0F;
    std::uint32_t final_samples = 0U;
    float maximum_attitude_error = 0.0F;
    float maximum_motor_step = 0.0F;
    std::array<float, 4U> previous_motor{};
    bool have_previous_motor = false;

    for (std::uint64_t step = 0U; step < 7500U; ++step) {
        const std::uint64_t now_us = (step + 1U) * kStepUs;
        const float time_s = static_cast<float>(step) * kDt;
        const SensorCombined imu = make_imu(plant, now_us, step);
        const VehicleAirData barometer = make_baro(plant, now_us, step);
        const VehicleLandDetected land = make_land(now_us, step == 0U);

        VehicleAttitude estimated_attitude{};
        VehicleLocalPosition estimated_position{};
        ASSERT_TRUE(estimator.process(
            imu, barometer, DistanceSensor{}, land, now_us,
            estimated_attitude, estimated_position));
        ASSERT_TRUE(estimated_attitude.valid);
        ASSERT_TRUE(estimated_position.valid);
        ASSERT_TRUE(estimated_position.z_valid);
        ASSERT_TRUE(estimated_position.vz_valid);

        ManualControlSetpoint manual{};
        manual.timestamp = now_us;
        manual.timestamp_sample = now_us;
        manual.roll = 0.0F;
        manual.pitch = 0.0F;
        manual.yaw = 0.0F;
        manual.throttle = time_s < 1.2F ? 0.70F : 0.50F;
        manual.seq = static_cast<std::uint32_t>(step + 1U);
        manual.valid = true;

        LinkStatus link{};
        link.timestamp = now_us;
        link.timestamp_sample = now_us;
        link.active_client_id = 7U;
        link.connected = true;
        link.heartbeat_valid = true;
        link.valid = true;

        VehicleStatus vehicle_status{};
        vehicle_status.timestamp = now_us;
        vehicle_status.timestamp_sample = now_us;
        vehicle_status.arming_state = shahbaz::msg::ArmingState::Armed;
        vehicle_status.nav_state = shahbaz::msg::NavState::Manual;
        vehicle_status.valid = true;

        Input flight_input{};
        flight_input.manual = manual;
        flight_input.position = estimated_position;
        flight_input.land = land;
        flight_input.link = link;
        flight_input.status = vehicle_status;
        flight_input.yaw_rad = estimator.core().attitude().yaw_rad;
        flight_input.now_us = now_us;
        flight_input.position_fresh = true;
        flight_input.manual_fresh = true;
        flight_input.land_fresh = true;
        flight_input.link_fresh = true;
        flight_input.status_fresh = true;

        const auto trajectory = flight_mode_manager.update(flight_input);
        ASSERT_TRUE(trajectory.valid);
        ASSERT_EQ(flight_mode_manager.mode(),
                  shahbaz::modules::flight_mode_manager::Mode::ManualAltitude);
        if (time_s >= 1.2F && !have_hold_target && std::isfinite(trajectory.z_m)) {
            captured_hold_z = trajectory.z_m;
            have_hold_target = true;
        }

        VehicleThrustSetpoint thrust{};
        VehicleAttitudeSetpoint attitude_setpoint{};
        ASSERT_TRUE(position_control.update(
            estimated_position,
            trajectory.z_m,
            trajectory.vz_m_s,
            trajectory.tilt_x_rad,
            trajectory.tilt_y_rad,
            trajectory.yaw_rad,
            kDt,
            now_us,
            thrust,
            attitude_setpoint,
            1.0F,
            (allocation.saturation_flags & 0x08U) != 0U,
            trajectory.yawspeed_rad_s));
        ASSERT_TRUE(thrust.valid);
        ASSERT_TRUE(attitude_setpoint.valid);

        VehicleRatesSetpoint rates{};
        ASSERT_TRUE(attitude_control.update(
            estimated_attitude, attitude_setpoint, kDt, now_us, rates));
        ASSERT_TRUE(rates.valid);

        VehicleTorqueSetpoint torque{};
        ASSERT_TRUE(rate_control.update(
            imu, rates, land, allocation, now_us, torque));
        ASSERT_TRUE(torque.valid);

        ActuatorMotors motors{};
        ControlAllocatorStatus next_allocation{};
        ASSERT_TRUE(control_allocator.update(
            torque, thrust, now_us, kDt, motors, next_allocation));
        ASSERT_TRUE(motors.valid);
        ASSERT_TRUE(next_allocation.valid);
        ASSERT_EQ(motors.valid_mask, 0x0FU);
        for (std::size_t motor = 0U; motor < 4U; ++motor) {
            ASSERT_TRUE(std::isfinite(motors.control[motor]));
            ASSERT_GE(motors.control[motor], 0.0F);
            ASSERT_LE(motors.control[motor], 1.0F);
            if (have_previous_motor) {
                maximum_motor_step = std::max(
                    maximum_motor_step,
                    std::fabs(motors.control[motor] - previous_motor[motor]));
            }
            previous_motor[motor] = motors.control[motor];
        }
        have_previous_motor = true;
        allocation = next_allocation;

        // Two samples of delay = 8 ms. The oldest command is applied now.
        const std::size_t slot = static_cast<std::size_t>(step % delay.size());
        const ActuatorMotors applied = delay[slot];
        delay[slot] = motors;

        const std::array<float, 3U> disturbance{{
            (time_s >= 8.0F && time_s < 8.08F) ? 0.015F : 0.0F,
            0.0F,
            (time_s >= 18.0F && time_s < 18.08F) ? -0.010F : 0.0F
        }};
        const float vertical_gust =
            (time_s >= 12.0F && time_s < 12.25F) ? 0.20F : 0.0F;
        plant.step(applied, vertical_gust, disturbance);

        for (const float angle : plant.angle_rad) {
            maximum_attitude_error = std::max(
                maximum_attitude_error, std::fabs(angle));
        }
        if (time_s >= 25.0F && have_hold_target) {
            const float altitude_error = std::fabs(plant.z_m - captured_hold_z);
            mean_final_altitude_error += altitude_error;
            maximum_final_altitude_error = std::max(
                maximum_final_altitude_error, altitude_error);
            ++final_samples;
        }
    }

    ASSERT_TRUE(have_hold_target);
    ASSERT_GT(final_samples, 0U);
    mean_final_altitude_error /= static_cast<float>(final_samples);

    EXPECT_LT(mean_final_altitude_error, 0.30F);
    // The last five seconds are the synthetic altitude-hold acceptance window.
    // This is a controller/plant software test, not a physical flight result.
    EXPECT_LT(maximum_final_altitude_error, 0.50F);
    EXPECT_LT(maximum_attitude_error, 0.15F);
    RecordProperty("altitude_hold_mean_abs_error_m", mean_final_altitude_error);
    RecordProperty("altitude_hold_peak_abs_error_m", maximum_final_altitude_error);
    EXPECT_LE(maximum_motor_step, 10.0F * kDt + 1.0e-5F);
    EXPECT_TRUE(std::isfinite(plant.z_m));
    EXPECT_TRUE(std::isfinite(plant.vz_m_s));

    SUCCEED() << "30 s production-core chain: final-5 s mean altitude error="
              << mean_final_altitude_error << " m, peak altitude error="
              << maximum_final_altitude_error << " m, max attitude magnitude="
              << maximum_attitude_error << " rad, max motor step="
              << maximum_motor_step;
}
} // namespace
