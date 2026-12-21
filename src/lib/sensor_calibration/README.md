# Sensor Calibration

`Rotation` covers the 24 proper signed axis permutations. `BoardForwardXComponentsUp` is the documented horizontal installation: sensor X points forward and the component side points upward, so the body FRD mapping is `(x, -y, -z)`. Confirm the actual module's printed axes with a six-direction bench check before flight.

Accelerometer calibration applies per-axis bias and positive scale before rotation. Gyroscope calibration removes per-axis bias before rotation. Barometer calibration uses a validated ground reference pressure and the standard-atmosphere approximation for relative altitude; it is not a substitute for validating pressure placement or environmental effects.
