# Sensor Calibration

- `Rotation` contains the 24 unique proper signed-axis permutations (orthonormal maps with determinant +1).
- `BoardForwardXComponentsUp` is the documented nominal horizontal installation: sensor X points forward and the component side points upward. Its vehicle FRD mapping is `(x, -y, -z)`.
- Accelerometer calibration applies per-axis bias and positive scale before rotation. Gyroscope calibration removes per-axis bias before rotation.
- Failed configuration or conversion leaves the previously accepted calibration and caller output unchanged. Non-finite and overflowed intermediate values are rejected.
- Barometer calibration uses a validated ground reference pressure and the standard-atmosphere approximation for relative altitude. It is not a substitute for validating pressure placement or environmental effects.

**Hardware gate:** the nominal MPU6050 mounting must not be assumed from this default. Before enabling the sensor on the vehicle, verify the module's printed axes and signs with a six-direction bench check (+X, -X, +Y, -Y, +Z, -Z) and record the result in the HIL evidence.
