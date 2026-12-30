# Commander

Commander is a deterministic, Host-testable policy core. It owns:

- Arm/disarm state transitions gated by `HealthResult`.
- Explicit AUTO takeoff/land requests and navigation state.
- Communications-loss hold (strictly more than 3 s) and the five-minute landing request timer.
- Immediate barometer-failure response, fresh ToF final-landing handoff, and explicit undefined states for sensor combinations outside the v1 safety envelope.
- Same-tick disarm on a valid confirmed landed indication during `Landing`.
- Flight-time accounting from the valid landed-to-airborne edge, excluding armed ground time.
- `LedControl` policy derived from fresh application-link and vehicle failsafe state.

The runtime adapter `CommanderModule.hpp` subscribes to IMU, air data, ToF, attitude, local position, LinkStatus, ManualControlSetpoint, VehicleLandDetected, VehicleCommand and ActuatorOutputStatus on the flight-control WorkQueue. It validates freshness and command ownership, resets the command replay window after an accepted takeover (including reconnects reusing the same client ID), then publishes VehicleStatus, ActuatorArmed, LedControl and FailsafeFlags. The appended FailsafeFlags outputs carry the primary reason, the +0.3 m/s NED-down descent setpoint, or the accepted ToF range for final landing. The adapter never writes motor topics. The system composition layer in T8.5 must instantiate it and route the FailsafeFlags handoff to the position/landing controller before flight use.

See [failsafe policy](failsafe/README.md) and [arming health checks](health_checks/README.md) for detailed contracts and Host verification boundaries.
