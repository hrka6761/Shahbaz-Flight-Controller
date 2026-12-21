# Quaternion Attitude Control

`AttitudeControl` canonicalizes quaternion error so equivalent `q` and `-q` choose the same short rotation, shapes a reference with a damped second-order angular-rate model, applies a reduced yaw weight, and clamps output angular-rate magnitude. `VehicleAttitude::delta_q_reset` is applied to the internal reference after estimator resets. Yaw is relative only; this controller does not claim an absolute heading source.

The current controller is an initial implementation. Independent tilt/yaw-axis decomposition and truth-profile/integration tests remain necessary before acceptance.
