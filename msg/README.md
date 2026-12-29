# Shahbaz message topics

## Responsibility and conventions

`messages.hpp` defines the typed, fixed-layout contracts exchanged through uORB. Every topic carries `timestamp` (publish time) and `timestamp_sample` (origin sample time), both monotonic microseconds. Physical values use SI units. Local vertical position/velocity/acceleration use NED Down-positive; HAGL is separate and positive upward. Body vectors use FRD.

Messages are trivially copyable POD-like structs with no strings, pointers or dynamic storage. New samples start with `valid == false`; unavailable floating-point values start as NaN. `ActuatorArmed::armed` starts false. These properties do not make concurrent publication safe by themselves; synchronization and atomic-copy guarantees belong to the uORB implementation.

## Topic registry and intended flow

The cadence column defines the event or source sample that causes publication. It deliberately does not claim a numeric Hz rate: sensor output rates and control-loop frequencies must be fixed from the configured driver timing and measured on the target board, not guessed in this message-contract task.

| Topic | Publisher | Intended consumers | Expected update cadence / trigger |
|---|---|---|---|
| `SensorAccel` | sensors / IMU driver | EKF, telemetry | Each valid or invalid IMU sample |
| `SensorGyro` | sensors / IMU driver | EKF, rate control, telemetry | Each IMU sample |
| `SensorBaro` | sensors / barometer driver | EKF, telemetry | Each barometer sample |
| `DistanceSensor` | sensors / ToF driver | EKF, land detector, telemetry | Each range sample |
| `SensorHygrometer` | sensors / SHT30 driver | telemetry | Each temperature/humidity sample |
| `SensorCombined` | sensors | EKF, rate control | Calibrated rates/specific force and integrated delta-angle/delta-velocity sample |
| `VehicleAirData` | sensors | EKF, telemetry | Barometer update |
| `VehicleAttitude` | EKF | attitude controller, telemetry | Estimator update |
| `VehicleLocalPosition` | EKF | position controller, land detector, telemetry | Vertical estimator update |
| `VehicleLandDetected` | land detector | Commander, position control | State change or detector update |
| `ManualControlInput` | Wi-Fi link | manual control | Accepted authenticated packet |
| `ManualControlSetpoint` | manual control | flight mode and position control | Validated fresh input |
| `TrajectorySetpoint` | flight mode / position control | attitude and rate controllers | Setpoint change or control update |
| `VehicleAttitudeSetpoint` | attitude / position control | rate controller | Attitude control update |
| `VehicleRatesSetpoint` | attitude controller | rate controller | Attitude control update |
| `VehicleTorqueSetpoint` | rate controller | control allocator | Rate control update |
| `VehicleThrustSetpoint` | position controller | control allocator | Thrust/altitude control update |
| `ActuatorMotors` | control allocator | PWM output driver, telemetry | Allocation update |
| `ControlAllocatorStatus` | control allocator | Commander, telemetry | Allocation update or saturation change |
| `ActuatorArmed` | Commander | PWM output driver, telemetry | Arm/disarm or safety-state change |
| `VehicleCommand` | Wi-Fi link / command validation | Commander | Accepted command packet |
| `VehicleStatus` | Commander | Wi-Fi link, LEDs, telemetry | State change or status update |
| `VehicleControlMode` | flight mode manager | control modules | Mode transition/update |
| `FailsafeFlags` | health checks | Commander | Health check update |
| `LinkStatus` | Wi-Fi link | manual control, Commander, LEDs, telemetry | Heartbeat, RSSI or session update |
| `LedControl` | Commander / link status logic | LED driver | Link indication change |
| `ParameterUpdate` | parameter manager | subscribed modules | Parameter generation change |

## Topic IDs

`TopicId` assigns explicit values 1 through 27. `TopicTraits<T>` maps each message type to exactly one ID. `kTopicIds` and a constexpr uniqueness check catch duplicate registry entries during compilation; unit tests verify all message-to-ID mappings.

## Build and tests

Host structural tests are in `test/unit/messages_test.cpp`. They check trivial copyability, standard layout, unique IDs, full type-to-ID mapping and fail-safe defaults. Run with CMake/CTest as described in `cmake/README.md` once the Host toolchain is installed.


### SensorCombined integration fields

`SensorCombined` retains the calibrated `gyro_rad`, `accel_m_s2` and interval durations, and appends `delta_angle_rad` (body-FRD rad) and `delta_velocity_m_s` (body-FRD specific-force integral, m/s). The first sample establishes a baseline and carries zero deltas; subsequent samples use trapezoidal integration. The fields are appended after the previous members so the offsets of the existing message members remain unchanged.
