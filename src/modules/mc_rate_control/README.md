# Multicopter Rate Control

The module wrapper validates fresh combined IMU and rate setpoints, computes angular acceleration from consecutive gyro samples, passes landed state and allocator saturation into the pure `RateControl`, and emits normalized `VehicleTorqueSetpoint`. Saturation direction is inferred from the current rate error and the allocator's per-axis limit bit.

The wrapper currently accepts messages as function arguments; uORB subscriptions, parameter updates, and measured end-to-end loop timing remain to be integrated.
