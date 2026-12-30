# Commander

Commander is a deterministic, Host-testable policy core. It owns:

- Arm/disarm state transitions gated by `HealthResult`.
- Explicit AUTO takeoff/land requests and navigation state.
- Communications-loss hold (strictly more than 3 s) and the five-minute landing request timer.
- Immediate barometer-failure response, fresh ToF final-landing handoff, and explicit undefined states for sensor combinations outside the v1 safety envelope.
- Same-tick disarm on a valid confirmed landed indication during `Landing`.
- Flight-time accounting from the valid landed-to-airborne edge, excluding armed ground time.
- `LedControl` policy derived from fresh application-link and vehicle failsafe state.

The caller supplies monotonic timestamps, validated sensor/link samples and the land-detector result through `FailsafeInput`. `update_led()` consumes a `LinkStatus` snapshot. The core itself does not own uORB subscriptions, WorkQueue scheduling, GPIO, motor outputs or the final landing controller. Those runtime connections must be supplied by the system composition layer in T8.5 before flight use.

See [failsafe policy](failsafe/README.md) and [arming health checks](health_checks/README.md) for detailed contracts and Host verification boundaries.
