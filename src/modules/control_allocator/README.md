# Control Allocator Module

The wrapper validates fresh torque/thrust messages, maps normalized body torques and upward thrust (`VehicleThrustSetpoint.xyz[2]` is negative for upward thrust) into the Quad-X allocator, applies per-cycle motor slew limits, and emits valid-mask actuator and saturation messages. Motors are bounded to `[0,1]`.

No physical plant claim is made by unit-level mixer checks. Closed-loop results require a documented plant model and later comparison with measured mass, inertia, thrust curve, and delay.
