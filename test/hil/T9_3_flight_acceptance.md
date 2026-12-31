# T9.3 — Flight acceptance evidence (not an authorization to fly)

This record is usable only after all G0–G7 evidence is accepted, a separate safety review is recorded, T9.2 passes, and the operator/safety observer approve the written test plan. A tether alone is not a safety system. Do not use this document to bypass those gates.

## Software-only verification (not flight acceptance)

The Host closed-loop integration test runs the production EKF, FlightModeManager, position/attitude/rate controllers, allocator and a deterministic plant for 30 seconds. During the final five seconds it records both mean and peak absolute error relative to the captured altitude target:

- Final-window mean absolute altitude error: `<0.30 m` (internal software target, stricter than but not a replacement for the PRD bound).
- Final-window peak absolute altitude error: `<0.50 m` (matches the PRD altitude-hold tolerance as a software simulation gate).
- Maximum attitude magnitude: `<0.15 rad`.
- Maximum motor-command step: bounded by the rate-control slew limit.

Existing Host tests separately cover manual climb/descent and altitude capture, explicit takeoff transition, explicit landing/descent, Commander landing/disarm on fresh `landed`, EKF barometer/ToF blending around the overlap boundary, independent HAGL and stale/out-of-range source invalidation.

These are deterministic Host tests only. They do not establish tethered/free-flight stability, real sensor fusion under vibration, aerodynamic disturbance rejection, or real 1–3 m altitude hold. Hardware flight evidence below remains pending and all G0–G7 plus safety-review gates remain mandatory.

## Required preflight record

- Gate evidence links and reviewer/date: pending
- Aircraft, firmware, controller and sensor revisions: pending
- Independent abort method and responsible operator: pending
- Approved environment, wind limit (<=2 m/s), altitude boundary and exclusion zone: pending
- Propeller/motor inspection and battery/charging record: pending
- Sensor validity and estimator log check: pending

## Staged evidence

| Stage | Required measurement | Result |
|---|---|---|
| Tethered stabilization | roll/pitch/yaw response and abort behavior | pending |
| 30 s altitude hold, 1–3 m | error remains within ±0.5 m; wind <=2 m/s | pending |
| Baro/ToF transition | no hard switch/jump; validity and HAGL separate | pending |
| Manual takeoff/landing | log setpoints, estimator and landed state | pending |
| Explicit automatic takeoff/landing | landed detection causes disarm | pending |
| Free flight review | permitted only after tethered pass and separate approval | pending |

Attach raw telemetry, video if available, weather, event timeline, and reviewer sign-off. No result may be inferred from simulation or bench data.
