# Quaternion Attitude Control

`AttitudeControl` converts a desired body-FRD-to-local-NED attitude
quaternion into `VehicleRatesSetpoint`. It uses scalar-first quaternions
and does not rely on Euler-angle feedback, avoiding the Gimbal-lock singularity
in the attitude-control path.

## Tilt priority and yaw convention

The controller first computes the shortest world-frame rotation that aligns
the current body-down axis with the desired body-down axis. That tilt rotation
is expressed in current body-FRD coordinates and receives the full attitude
gain. The residual rotation around the aligned body-down axis is yaw; its angle
is multiplied by `yaw_weight`. Yaw is added after tilt has been allocated
its rate budget, so a large yaw request cannot reduce roll/pitch correction.
The final vector magnitude is constrained by `rate_limit`.

Yaw is **relative to the initial estimator heading**. No absolute heading or
geographic north is available in this v1 controller. Gyroscope bias can cause
heading drift and this loop does not correct it.

## Reference model and estimator resets

A damped second-order reference model (`reference_frequency` and
`damping`) smooths attitude setpoint steps. Its angular-rate state is
represented in local NED, bounded by `rate_limit`, and integrated by
left-multiplying a delta quaternion into the body-to-world reference.

The estimator's `VehicleAttitude::delta_q_reset` is applied to the internal
reference when the reset delta changes, preserving the attitude error across
EKF attitude resets. Equivalent `q` and `-q` representations select
the same shortest rotation, including a deterministic tie-break at 180 degrees.

Input quaternions are checked for finite, non-zero norm before normalization.
Invalid setpoints, non-finite timing and infinite yaw feed-forward reject the
update without replacing the last valid shaped reference. A NaN yaw feed-forward
means no yaw slew command.

## Runtime module and output ownership

`AttitudeControlModule` subscribes to `VehicleAttitude`,
`VehicleAttitudeSetpoint`, `ActuatorArmed` and
`VehicleControlMode`. Topic callbacks only schedule a WorkItem on the
injected attitude-control WorkQueue. Only a new current-attitude sample advances
the reference model. A bounded periodic wake expires stale inputs and publishes
an invalid `VehicleRatesSetpoint` if the estimate, desired attitude,
arming state or attitude mode is stale or disabled.

The output is body-FRD angular rate in rad/s for the inner `mc_rate_control`
loop. This module does not publish torque or thrust, and does not arm/disarm or
control actuators. Collective vertical thrust is owned by `mc_pos_control`.

## Verification scope

Host tests cover tilt direction, large-yaw priority, `q/-q` equivalence,
rate limits, the antiparallel tilt case, second-order reference shaping, reset
delta handling, relative-yaw semantics, invalid quaternion preservation, stale
expiry, armed/mode gating and uORB/WorkQueue callback registration. Host tests
do not measure physical loop latency, gyroscope bias drift or flight stability;
those require target/bench validation.
