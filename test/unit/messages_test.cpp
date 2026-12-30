/**
 * @file messages_test.cpp
 * @brief POD layout, unique topic IDs and safe-default tests for uORB messages.
 */

#include <cmath>
#include <cstddef>
#include <type_traits>

#include <gtest/gtest.h>

#include "messages.hpp"

#define SHAHBAZ_CHECK_MESSAGE_TYPE(Type) \
    static_assert(std::is_trivially_copyable<Type>::value, #Type " must be trivially copyable"); \
    static_assert(std::is_standard_layout<Type>::value, #Type " must be standard layout")

SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::SensorAccel);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::SensorGyro);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::SensorBaro);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::DistanceSensor);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::SensorHygrometer);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::SensorCombined);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleAirData);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleAttitude);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleLocalPosition);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleLandDetected);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::ManualControlInput);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::ManualControlSetpoint);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::TrajectorySetpoint);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleAttitudeSetpoint);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleRatesSetpoint);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleTorqueSetpoint);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleThrustSetpoint);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::ActuatorMotors);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::ControlAllocatorStatus);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::ActuatorArmed);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleCommand);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleStatus);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::VehicleControlMode);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::FailsafeFlags);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::LinkStatus);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::LedControl);
SHAHBAZ_CHECK_MESSAGE_TYPE(shahbaz::msg::ParameterUpdate);

#undef SHAHBAZ_CHECK_MESSAGE_TYPE

TEST(Messages, TopicIdsAreUniqueAndCountMatchesRegistry)
{
    EXPECT_EQ(shahbaz::msg::kTopicIds.size(), 27U);
    EXPECT_TRUE(shahbaz::msg::topic_ids_are_unique());
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::SensorAccel>(), shahbaz::msg::TopicId::SensorAccel);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::SensorGyro>(), shahbaz::msg::TopicId::SensorGyro);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::SensorBaro>(), shahbaz::msg::TopicId::SensorBaro);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::DistanceSensor>(), shahbaz::msg::TopicId::DistanceSensor);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::SensorHygrometer>(), shahbaz::msg::TopicId::SensorHygrometer);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::SensorCombined>(), shahbaz::msg::TopicId::SensorCombined);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleAirData>(), shahbaz::msg::TopicId::VehicleAirData);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleAttitude>(), shahbaz::msg::TopicId::VehicleAttitude);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleLocalPosition>(), shahbaz::msg::TopicId::VehicleLocalPosition);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleLandDetected>(), shahbaz::msg::TopicId::VehicleLandDetected);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::ManualControlInput>(), shahbaz::msg::TopicId::ManualControlInput);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::ManualControlSetpoint>(), shahbaz::msg::TopicId::ManualControlSetpoint);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::TrajectorySetpoint>(), shahbaz::msg::TopicId::TrajectorySetpoint);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleAttitudeSetpoint>(), shahbaz::msg::TopicId::VehicleAttitudeSetpoint);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleRatesSetpoint>(), shahbaz::msg::TopicId::VehicleRatesSetpoint);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleTorqueSetpoint>(), shahbaz::msg::TopicId::VehicleTorqueSetpoint);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleThrustSetpoint>(), shahbaz::msg::TopicId::VehicleThrustSetpoint);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::ActuatorMotors>(), shahbaz::msg::TopicId::ActuatorMotors);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::ControlAllocatorStatus>(), shahbaz::msg::TopicId::ControlAllocatorStatus);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::ActuatorArmed>(), shahbaz::msg::TopicId::ActuatorArmed);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleCommand>(), shahbaz::msg::TopicId::VehicleCommand);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleStatus>(), shahbaz::msg::TopicId::VehicleStatus);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::VehicleControlMode>(), shahbaz::msg::TopicId::VehicleControlMode);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::FailsafeFlags>(), shahbaz::msg::TopicId::FailsafeFlags);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::LinkStatus>(), shahbaz::msg::TopicId::LinkStatus);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::LedControl>(), shahbaz::msg::TopicId::LedControl);
    EXPECT_EQ(shahbaz::msg::topic_id_of<shahbaz::msg::ParameterUpdate>(), shahbaz::msg::TopicId::ParameterUpdate);
}

TEST(Messages, NewMessagesStartInvalidAndDisarmed)
{
    EXPECT_FALSE(shahbaz::msg::SensorAccel{}.valid);
    EXPECT_FALSE(shahbaz::msg::SensorGyro{}.valid);
    EXPECT_FALSE(shahbaz::msg::SensorBaro{}.valid);
    EXPECT_FALSE(shahbaz::msg::DistanceSensor{}.valid);
    EXPECT_FALSE(shahbaz::msg::SensorHygrometer{}.valid);
    EXPECT_FALSE(shahbaz::msg::SensorCombined{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleAirData{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleAttitude{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleLocalPosition{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleLandDetected{}.valid);
    EXPECT_FALSE(shahbaz::msg::ManualControlInput{}.valid);
    EXPECT_FALSE(shahbaz::msg::ManualControlSetpoint{}.valid);
    EXPECT_FALSE(shahbaz::msg::TrajectorySetpoint{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleAttitudeSetpoint{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleRatesSetpoint{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleTorqueSetpoint{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleThrustSetpoint{}.valid);
    EXPECT_FALSE(shahbaz::msg::ActuatorMotors{}.valid);
    EXPECT_FALSE(shahbaz::msg::ControlAllocatorStatus{}.valid);
    EXPECT_FALSE(shahbaz::msg::ActuatorArmed{}.armed);
    EXPECT_FALSE(shahbaz::msg::ActuatorArmed{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleCommand{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleStatus{}.valid);
    EXPECT_FALSE(shahbaz::msg::VehicleControlMode{}.valid);
    EXPECT_FALSE(shahbaz::msg::FailsafeFlags{}.valid);
    EXPECT_EQ(shahbaz::msg::FailsafeFlags{}.reason, shahbaz::msg::FailsafeReason::None);
    EXPECT_FALSE(shahbaz::msg::FailsafeFlags{}.emergency_descent);
    EXPECT_FALSE(shahbaz::msg::FailsafeFlags{}.tof_final_land);
    EXPECT_FALSE(shahbaz::msg::LinkStatus{}.valid);
    EXPECT_EQ(shahbaz::msg::LinkStatus{}.control_lease_generation, 0U);
    EXPECT_FALSE(shahbaz::msg::LedControl{}.valid);
    EXPECT_FALSE(shahbaz::msg::ParameterUpdate{}.valid);
}

TEST(Messages, AllUnavailableFloatingPointFieldsStartAsNan)
{
    const auto expect_nan = [](const float value) { EXPECT_TRUE(std::isnan(value)); };
    const auto expect_nan_array = [&expect_nan](const float* values, const std::size_t count) {
        for (std::size_t index = 0U; index < count; ++index) {
            expect_nan(values[index]);
        }
    };

    const shahbaz::msg::SensorAccel accel{};
    expect_nan_array(accel.xyz_m_s2, 3U);

    const shahbaz::msg::SensorGyro gyro{};
    expect_nan_array(gyro.xyz_rad_s, 3U);

    const shahbaz::msg::SensorBaro baro{};
    expect_nan(baro.pressure_pa);
    expect_nan(baro.temperature_c);
    expect_nan(baro.altitude_rel_m);

    const shahbaz::msg::DistanceSensor distance{};
    expect_nan(distance.current_distance_m);
    expect_nan(distance.min_distance_m);
    expect_nan(distance.max_distance_m);

    const shahbaz::msg::SensorHygrometer hygrometer{};
    expect_nan(hygrometer.temperature_c);
    expect_nan(hygrometer.humidity_rh);

    const shahbaz::msg::SensorCombined combined{};
    expect_nan_array(combined.gyro_rad, 3U);
    expect_nan_array(combined.accel_m_s2, 3U);
    expect_nan(combined.gyro_integral_dt_s);
    expect_nan(combined.accel_integral_dt_s);
    expect_nan_array(combined.delta_angle_rad, 3U);
    expect_nan_array(combined.delta_velocity_m_s, 3U);

    const shahbaz::msg::VehicleAirData air_data{};
    expect_nan(air_data.baro_alt_rel_m);
    expect_nan(air_data.pressure_pa);
    expect_nan(air_data.temperature_c);

    const shahbaz::msg::VehicleAttitude attitude{};
    expect_nan_array(attitude.q, 4U);

    const shahbaz::msg::VehicleLocalPosition local_position{};
    expect_nan(local_position.z_m);
    expect_nan(local_position.vz_m_s);
    expect_nan(local_position.az_m_s2);
    expect_nan(local_position.hagl_m);
    expect_nan(local_position.takeoff_alt_ref_m);
    expect_nan(local_position.z_uncertainty_m);
    expect_nan(local_position.vz_uncertainty_m_s);
    expect_nan(local_position.hagl_uncertainty_m);

    const shahbaz::msg::ManualControlInput manual_input{};
    expect_nan(manual_input.roll);
    expect_nan(manual_input.pitch);
    expect_nan(manual_input.yaw);
    expect_nan(manual_input.throttle);

    const shahbaz::msg::ManualControlSetpoint manual_setpoint{};
    expect_nan(manual_setpoint.roll);
    expect_nan(manual_setpoint.pitch);
    expect_nan(manual_setpoint.yaw);
    expect_nan(manual_setpoint.throttle);

    const shahbaz::msg::TrajectorySetpoint trajectory{};
    expect_nan(trajectory.z_m);
    expect_nan(trajectory.vz_m_s);
    expect_nan(trajectory.yaw_rad);
    expect_nan(trajectory.yawspeed_rad_s);
    expect_nan(trajectory.tilt_x_rad);
    expect_nan(trajectory.tilt_y_rad);

    const shahbaz::msg::VehicleAttitudeSetpoint attitude_setpoint{};
    expect_nan_array(attitude_setpoint.q_d, 4U);
    expect_nan(attitude_setpoint.yaw_sp_move_rate_rad_s);

    const shahbaz::msg::VehicleRatesSetpoint rates_setpoint{};
    expect_nan(rates_setpoint.roll_rad_s);
    expect_nan(rates_setpoint.pitch_rad_s);
    expect_nan(rates_setpoint.yaw_rad_s);

    const shahbaz::msg::VehicleTorqueSetpoint torque_setpoint{};
    expect_nan_array(torque_setpoint.xyz, 3U);

    const shahbaz::msg::VehicleThrustSetpoint thrust_setpoint{};
    expect_nan_array(thrust_setpoint.xyz, 3U);

    const shahbaz::msg::ActuatorMotors motors{};
    expect_nan_array(motors.control, 4U);

    const shahbaz::msg::ControlAllocatorStatus allocator_status{};
    expect_nan(allocator_status.limiting_scale);
    expect_nan(allocator_status.achieved_thrust);

    const shahbaz::msg::VehicleCommand command{};
    expect_nan_array(command.param, 7U);

    const shahbaz::msg::FailsafeFlags failsafe{};
    expect_nan(failsafe.vertical_speed_setpoint_m_s);
    expect_nan(failsafe.tof_distance_m);
}

TEST(Messages, InvalidFloatFieldsUseNanAndQuaternionResetUsesIdentity)
{
    const shahbaz::msg::SensorAccel accel{};
    EXPECT_TRUE(std::isnan(accel.xyz_m_s2[0U]));
    EXPECT_TRUE(std::isnan(shahbaz::msg::SensorGyro{}.xyz_rad_s[0U]));
    EXPECT_TRUE(std::isnan(shahbaz::msg::SensorBaro{}.pressure_pa));
    EXPECT_TRUE(std::isnan(shahbaz::msg::DistanceSensor{}.current_distance_m));
    EXPECT_TRUE(std::isnan(shahbaz::msg::SensorHygrometer{}.temperature_c));
    EXPECT_TRUE(std::isnan(shahbaz::msg::SensorCombined{}.gyro_rad[0U]));
    EXPECT_TRUE(std::isnan(shahbaz::msg::VehicleAirData{}.baro_alt_rel_m));
    EXPECT_TRUE(std::isnan(shahbaz::msg::VehicleLocalPosition{}.z_m));
    EXPECT_TRUE(std::isnan(shahbaz::msg::ManualControlInput{}.roll));
    EXPECT_TRUE(std::isnan(shahbaz::msg::ManualControlSetpoint{}.throttle));
    EXPECT_TRUE(std::isnan(shahbaz::msg::TrajectorySetpoint{}.z_m));
    const shahbaz::msg::VehicleAttitude attitude{};
    EXPECT_TRUE(std::isnan(attitude.q[0U]));
    EXPECT_FLOAT_EQ(attitude.delta_q_reset[0U], 1.0F);
    EXPECT_FLOAT_EQ(attitude.delta_q_reset[1U], 0.0F);
    EXPECT_TRUE(std::isnan(shahbaz::msg::VehicleAttitudeSetpoint{}.q_d[0U]));
    EXPECT_TRUE(std::isnan(shahbaz::msg::VehicleRatesSetpoint{}.roll_rad_s));
    EXPECT_TRUE(std::isnan(shahbaz::msg::VehicleTorqueSetpoint{}.xyz[0U]));
    EXPECT_TRUE(std::isnan(shahbaz::msg::VehicleThrustSetpoint{}.xyz[0U]));
    EXPECT_TRUE(std::isnan(shahbaz::msg::ActuatorMotors{}.control[0U]));
    EXPECT_TRUE(std::isnan(shahbaz::msg::VehicleCommand{}.param[0U]));
}
