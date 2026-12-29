# Control Allocator Module

The wrapper validates fresh torque/thrust messages, maps normalized body torques and upward thrust (`VehicleThrustSetpoint.xyz[2]` is negative for upward thrust) into the Quad-X allocator, applies per-cycle motor slew limits, and emits valid-mask actuator and saturation messages.

The v1 quad supports vertical-only, non-reversing thrust: lateral thrust and positive body-z thrust are rejected instead of being silently discarded. Torque/thrust sample times must be fresh and aligned within the configured maximum age. Invalid input clears the output messages and does not advance motor slew history.

`ControlAllocatorStatus.achieved_thrust` reports the mean motor command after slew limiting, not the pre-slew demand. A slew-limited output reports `MotorLimit`; mixer priority and axis saturation are reported separately.

No physical plant claim is made by unit-level mixer checks. Closed-loop results require a documented plant model and later comparison with measured mass, inertia, thrust curve, actuator delay, and motor/ESC signs. Confirm motor order and yaw direction on the assembled frame **without propellers** before connecting propellers or arming.

## Closed-loop Host Plant regression (T6.5)

`test/unit/control_allocator_closed_loop_test.cpp` connects the production
`ControlAllocatorModule` and Quad-X mixer to a deterministic synthetic Plant.
The Plant integrates local-NED vertical position/velocity and all three
body-FRD angular axes using the four delayed motor commands. The controller applies
bounded vertical PD, attitude PD, the production allocator's motor slew limit,
and explicit invalid/stale-input rejection.

The 30 s scenario includes a 1 m climb, altitude hold, a bounded vertical gust,
and brief roll/yaw torque disturbances. It asserts finite bounded motor
outputs, the configured per-step slew bound, bounded altitude overshoot,
small mean altitude error over the final 5 s, and bounded attitude excursion.
A second scenario proves that stale input invalidates outputs rather than
replaying the previous motor command.

### Synthetic Plant assumptions and interpretation

- Mass: 1.2 kg; diagonal inertia: (0.020, 0.020, 0.040) kg·m².
- Per-motor thrust: (F_i = m g u_i^2), with normalized motor command
  (u_i in [0,1]); this makes (u_i=0.5) the nominal level-hover point.
- Maximum normalized axis torque scale: 0.80 N·m; simple linear motor-mix
  projection, diagonal rotational dynamics, and 0.025 N·m/(rad/s) rate damping.
- Fixed integration step: 2 ms with an explicit 8 ms motor-command/ESC delay.
- Deterministic measurement noise: ±2 mm position, ±0.01 m/s vertical speed,
  ±0.5 mrad attitude and ±0.002 rad/s angular rate.
- Vertical acceleration includes gravity, thrust-vector vertical projection,
  and a bounded synthetic gust; brief roll/yaw torque disturbances are injected.
- Controller gains, noise phases and disturbance durations are fixed in source.
  These are regression fixtures, not identified airframe or ESC parameters.

This is a deliberately transparent vertical-plus-three-axis-attitude test
Plant, not a validated aerodynamic 6-DoF model. The numerical assertions are
regression bounds for these stated assumptions only. They are not PRD flight
acceptance limits, hover-thrust calibration, proof of real-world stability,
or permission to install propellers. Mass, center of gravity, inertia,
motor/propeller thrust curves, motor order/signs, actuator delay, and ESC
response must later be measured and compared during safe bench/HIL work.

## Production-core closed-loop integration

`test/unit/flight_control_closed_loop_integration_test.cpp` runs the real
Host-testable control chain in data-flow order:

`EkfEstimator → FlightModeManager → PositionControl → AttitudeControl → RateControlCore → ControlAllocatorModule → ActuatorMotors → Plant`.

The test runs 7,500 control epochs at 250 Hz (30 seconds), beginning with a
manual climb request and transitioning to altitude hold. It feeds synthetic
IMU and barometer samples back through the EKF, uses an explicit 8 ms actuator
delay, deterministic bounded IMU/barometer noise, a vertical gust and brief
roll/yaw torque disturbances. It checks the validity of every production-core
output, normalized motor bounds, the allocator slew bound, final altitude
error and attitude excursion.

The allocator-only regression separately runs 15,000 epochs at 500 Hz and
covers a 1 m altitude step, hold, bounded disturbances, stale-demand rejection
and actuator-output bounds.

These are Host regression fixtures using stated synthetic parameters. Their
assertion limits are not PRD flight acceptance limits and do not establish
real-airframe stability. Real mass, centre of gravity, inertia, thrust curves,
motor/propeller mapping, ESC response and delays still require measurement and
safe bench/HIL validation before any flight claim.
