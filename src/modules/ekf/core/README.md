# EKF Core

The initial ten error-state slots are ordered as attitude error (3), vertical velocity (1), vertical position (1), gyro bias (3), vertical accelerometer bias (1), and barometer offset (1). The current implementation provides quaternion gyro propagation, NED-down vertical propagation, scalar barometer updates, zero-rate gyro bias updates, and bounded positive diagonal covariance.

This is an initial estimator core, not flight-validated. Full covariance cross terms, accelerometer gravity aiding/gating, delayed sensor fusion, and quantified roll/pitch truth-profile performance remain required before the EKF task can pass.
