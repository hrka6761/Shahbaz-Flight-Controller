/**
 * @file FlightTopics.hpp
 * @brief Fixed-storage uORB topic set owned by the application composition root.
 */
#pragma once

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::app {

struct FlightTopics final {
    explicit FlightTopics(
        platform::Mutex& data_mutex,
        platform::Mutex& callback_mutex) noexcept
        : sensor_accel(msg::TopicId::SensorAccel, data_mutex, callback_mutex),
          sensor_gyro(msg::TopicId::SensorGyro, data_mutex, callback_mutex),
          sensor_baro(msg::TopicId::SensorBaro, data_mutex, callback_mutex),
          distance_sensor(msg::TopicId::DistanceSensor, data_mutex, callback_mutex),
          sensor_hygrometer(msg::TopicId::SensorHygrometer, data_mutex, callback_mutex),
          sensor_combined(msg::TopicId::SensorCombined, data_mutex, callback_mutex),
          vehicle_air_data(msg::TopicId::VehicleAirData, data_mutex, callback_mutex),
          vehicle_attitude(msg::TopicId::VehicleAttitude, data_mutex, callback_mutex),
          vehicle_local_position(msg::TopicId::VehicleLocalPosition, data_mutex, callback_mutex),
          vehicle_land_detected(msg::TopicId::VehicleLandDetected, data_mutex, callback_mutex),
          manual_control_input(msg::TopicId::ManualControlInput, data_mutex, callback_mutex),
          manual_control_setpoint(msg::TopicId::ManualControlSetpoint, data_mutex, callback_mutex),
          trajectory_setpoint(msg::TopicId::TrajectorySetpoint, data_mutex, callback_mutex),
          vehicle_attitude_setpoint(msg::TopicId::VehicleAttitudeSetpoint, data_mutex, callback_mutex),
          vehicle_rates_setpoint(msg::TopicId::VehicleRatesSetpoint, data_mutex, callback_mutex),
          vehicle_torque_setpoint(msg::TopicId::VehicleTorqueSetpoint, data_mutex, callback_mutex),
          vehicle_thrust_setpoint(msg::TopicId::VehicleThrustSetpoint, data_mutex, callback_mutex),
          actuator_motors(msg::TopicId::ActuatorMotors, data_mutex, callback_mutex),
          control_allocator_status(msg::TopicId::ControlAllocatorStatus, data_mutex, callback_mutex),
          actuator_armed(msg::TopicId::ActuatorArmed, data_mutex, callback_mutex),
          vehicle_command(msg::TopicId::VehicleCommand, data_mutex, callback_mutex),
          vehicle_status(msg::TopicId::VehicleStatus, data_mutex, callback_mutex),
          vehicle_control_mode(msg::TopicId::VehicleControlMode, data_mutex, callback_mutex),
          failsafe_flags(msg::TopicId::FailsafeFlags, data_mutex, callback_mutex),
          link_status(msg::TopicId::LinkStatus, data_mutex, callback_mutex),
          led_control(msg::TopicId::LedControl, data_mutex, callback_mutex),
          parameter_update(msg::TopicId::ParameterUpdate, data_mutex, callback_mutex),
          actuator_output_status(msg::TopicId::ActuatorOutputStatus, data_mutex, callback_mutex)
    {
    }

    middleware::uorb::Topic<msg::SensorAccel> sensor_accel;
    middleware::uorb::Topic<msg::SensorGyro> sensor_gyro;
    middleware::uorb::Topic<msg::SensorBaro> sensor_baro;
    middleware::uorb::Topic<msg::DistanceSensor> distance_sensor;
    middleware::uorb::Topic<msg::SensorHygrometer> sensor_hygrometer;
    middleware::uorb::Topic<msg::SensorCombined> sensor_combined;
    middleware::uorb::Topic<msg::VehicleAirData> vehicle_air_data;
    middleware::uorb::Topic<msg::VehicleAttitude> vehicle_attitude;
    middleware::uorb::Topic<msg::VehicleLocalPosition> vehicle_local_position;
    middleware::uorb::Topic<msg::VehicleLandDetected> vehicle_land_detected;
    middleware::uorb::Topic<msg::ManualControlInput> manual_control_input;
    middleware::uorb::Topic<msg::ManualControlSetpoint> manual_control_setpoint;
    middleware::uorb::Topic<msg::TrajectorySetpoint> trajectory_setpoint;
    middleware::uorb::Topic<msg::VehicleAttitudeSetpoint> vehicle_attitude_setpoint;
    middleware::uorb::Topic<msg::VehicleRatesSetpoint> vehicle_rates_setpoint;
    middleware::uorb::Topic<msg::VehicleTorqueSetpoint> vehicle_torque_setpoint;
    middleware::uorb::Topic<msg::VehicleThrustSetpoint> vehicle_thrust_setpoint;
    middleware::uorb::Topic<msg::ActuatorMotors> actuator_motors;
    middleware::uorb::Topic<msg::ControlAllocatorStatus> control_allocator_status;
    middleware::uorb::Topic<msg::ActuatorArmed> actuator_armed;
    middleware::uorb::Topic<msg::VehicleCommand> vehicle_command;
    middleware::uorb::Topic<msg::VehicleStatus> vehicle_status;
    middleware::uorb::Topic<msg::VehicleControlMode> vehicle_control_mode;
    middleware::uorb::Topic<msg::FailsafeFlags> failsafe_flags;
    middleware::uorb::Topic<msg::LinkStatus> link_status;
    middleware::uorb::Topic<msg::LedControl> led_control;
    middleware::uorb::Topic<msg::ParameterUpdate> parameter_update;
    middleware::uorb::Topic<msg::ActuatorOutputStatus> actuator_output_status;
};

} // namespace shahbaz::app
