# Control Allocator Module

The wrapper validates fresh torque/thrust messages, maps normalized body torques and upward thrust (`VehicleThrustSetpoint.xyz[2]` is negative for upward thrust) into the Quad-X allocator, applies per-cycle motor slew limits, and emits valid-mask actuator and saturation messages.

The v1 quad supports vertical-only, non-reversing thrust: lateral thrust and positive body-z thrust are rejected instead of being silently discarded. Torque/thrust sample times must be fresh and aligned within the configured maximum age. Invalid input clears the output messages and does not advance motor slew history.

`ControlAllocatorStatus.achieved_thrust` reports the mean motor command after slew limiting, not the pre-slew demand. A slew-limited output reports `MotorLimit`; mixer priority and axis saturation are reported separately.

No physical plant claim is made by unit-level mixer checks. Closed-loop results require a documented plant model and later comparison with measured mass, inertia, thrust curve, actuator delay, and motor/ESC signs. Confirm motor order and yaw direction on the assembled frame **without propellers** before connecting propellers or arming.
