# Multicopter Position Control

The vertical controller consumes `VehicleLocalPosition` z/vz in NED and a
`TrajectorySetpoint`. Both z and vertical speed use down-positive signs:
a climb target is a smaller (more negative) z and commands negative vz; descent
commands positive vz. `hagl_m` is not used as local altitude. If z is invalid or
the caller selects NaN z, a finite direct vertical-speed request may be used;
otherwise the controller fails closed.

## Vertical PID and thrust limits

The outer position P loop converts z error into a bounded vz request. The inner
velocity PID uses a filtered derivative of measured vz, bounded integral,
anti-windup against upper/lower total-thrust limits and allocator saturation.
Collective hover thrust is compensated by the vertical projection of the
limited desired thrust vector. A configured horizontal thrust margin is
reserved before applying the maximum total thrust. Combined x/y tilt is
bounded by one cone, not by independent per-axis clamps.

`ControlMath` converts an upward (negative-z) NED force vector into a
normalized body-FRD-to-local-NED attitude quaternion and body thrust vector.
Body collective is emitted on negative FRD Z. During spoolup/ready, the
collective command may be zero while attitude remains valid; a non-zero
direction-only reference is used for quaternion construction, then the actual
zero thrust value is restored.

## Takeoff state machine

`TakeoffHandling` uses monotonic microseconds and explicit states:
`Disarmed -> Spoolup -> ReadyForTakeoff -> Rampup -> Flight`. Arming alone
never initiates takeoff. The state machine requires an explicit AUTO/manual
upward request and fresh ground contact before beginning its smoothstep ramp.
A clock rewind restarts spoolup; disarm always resets it. If this module starts
while the vehicle is already airborne, it bypasses the zero-thrust ready hold
and resumes full altitude control. Landing and disarming remain Commander responsibilities.

## Runtime module and topic ownership

`PositionControlModule` runs on the injected position-control WorkQueue.
It subscribes to EKF local position, trajectory, arming, land detection,
control mode and allocator status. Only a new EKF position sample advances the
PID/takeoff timers; duplicate and out-of-order EKF timestamps do not double
integrate. A periodic 10 ms wake checks timeouts even if publishers stop.
When disarmed, mode-disabled, or required data become stale/invalid, both
attitude and thrust snapshots are published invalid.

This module is the owner of `VehicleThrustSetpoint` in the control chain.
`mc_rate_control` publishes torque only and `mc_att_control` publishes
rate setpoints only; neither may replace collective thrust.

## Verification and limits

Host tests cover NED sign, velocity fallback, invalid EKF fail-closed behavior,
PID anti-windup, tilt cone and thrust margin, quaternion alignment, zero-thrust
spoolup outputs, exact takeoff timing, disarm/clock rewind, uORB/WorkQueue
publication and periodic stale expiry. Host tests do not calibrate hover thrust,
motor thrust curves or ESC dynamics. Those values must be established during
later bench/HIL work before any flight testing. No physical test or tuning is
claimed by this task.
