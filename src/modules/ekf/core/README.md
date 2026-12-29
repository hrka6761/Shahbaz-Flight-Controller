# EKF Core — 10-state Error-State Estimator

## State definition

The nominal state stores 11 scalar values because the unit quaternion uses four
floating-point numbers but has only three independent rotational degrees of
freedom:

| Nominal quantity | Storage | Units |
|---|---:|---|
| Body-FRD to NED quaternion | 4 (3 DOF) | unitless |
| Down velocity, vz | 1 | m/s |
| Down position, z | 1 | m |
| Gyroscope bias | 3 | rad/s |
| Down accelerometer bias | 1 | m/s² |
| Barometer offset | 1 | m |

The error vector has **10 components**, ordered as:

| Index | Error | Units |
|---:|---|---|
| 0–2 | right-multiplicative attitude error, δθ_FRD | rad |
| 3 | down-velocity error, δvz | m/s |
| 4 | down-position error, δz | m |
| 5–7 | gyro-bias error, δbg | rad/s |
| 8 | down accelerometer-bias error, δba,z | m/s² |
| 9 | barometer-offset error, δbh | m |

There are no extra states hidden in the covariance: P is a fixed 10×10
single-precision matrix. Do not describe this state as “12 DoF”.

## Frames, signs and assumptions

The quaternion maps body-FRD vectors into local NED. The position and velocity
states are positive down. The accelerometer input is specific force in body
FRD; when stationary and level it is approximately [0, 0, -9.80665] m/s².
Vertical acceleration is the down component of the rotated specific force plus
gravity, less the estimated down accelerometer bias. Yaw is relative and
integrated from gyro only. There is no magnetometer or other absolute heading
observation in v1, and gravity cannot observe yaw.

## Propagation and covariance

Gyro bias is removed before quaternion propagation. The linearized error
transition includes attitude-rate cross coupling, attitude-to-gyro-bias
coupling, vertical position/velocity coupling, the attitude sensitivity of
vertical specific force, and down accelerometer-bias coupling.

The full covariance prediction is

\[
P_{k+1}=F_k P_k F_k^T + Q_k
\]

where Q includes gyro white noise, integrated vertical acceleration noise,
gyro-bias random walk, accelerometer-bias random walk and barometer-offset
random walk. The matrix is explicitly symmetrized after propagation and
measurement updates. Diagonal elements are clamped to
[1e-9, 1e6]; pairwise correlations are bounded relative to their diagonal
variances to protect float32 arithmetic. All calculations use fixed-size
arrays, with no heap allocation.

## Measurement updates

- **Gravity vector:** normalized accelerometer direction is compared with the
  body-frame NED-down unit vector predicted by the quaternion. Norm must lie
  between 0.85g and 1.15g and direction residual must be no greater than
  1.8 m/s². This rejects significant sustained horizontal acceleration instead
  of treating it as tilt. The rank-two observation corrects roll/pitch only.
- **Zero-rate gyro:** only called with an explicit stationary=true gate and
  measured rate norm no greater than 0.15 rad/s. Each gyro bias axis is updated
  with a scalar Kalman observation.
- **Barometer:** observes z_down + barometer_offset. The scalar update uses
  the full covariance and Joseph covariance form.
- Measurement updates apply the error correction to the nominal quaternion,
  vertical states and bias states, then use Joseph form:
  (I-KH)P(I-KH)ᵀ + KRKᵀ.

## IMU down-sampling and delayed measurements

ImuDownSampler trapezoidally integrates each input sample interval and emits
an ImuDelta after its configured interval (4 ms by default). Invalid values,
non-monotonic timestamps and excessive gaps reset the accumulator. The output
contains both delta-angle and delta-velocity integrals and can be passed
directly to EkfCore::predict(const ImuDelta&).

DelayedMeasurementBuffer<T,N> wraps the existing fixed-capacity systemlib
RingBuffer. It stores monotonically timestamped delayed sensor values,
explicitly overwrites the oldest entry at capacity and returns the latest
sample at or before an IMU timestamp. It is intended for delayed I²C aiding;
the caller chooses the fusion horizon and owns sample-age validation.

## Truth-profile verification

The Host tests use static truth attitudes at (roll, pitch) profiles
(6°, -5°), (-7°, 6°) and (4°, 7°), propagate a 250 Hz stationary IMU profile for 0.8 s with a fixed gyro bias
(0.003, -0.002, 0.001) rad/s and deterministic accelerometer component noise
up to 0.006g, then apply gravity direction updates and assert roll/pitch errors below
1°. This is a quasi-static gravity-aiding profile, not a flight qualification.
A separate sustained 0.30g lateral-acceleration test checks the rejection gate.
Yaw drift is tested over one second with a 0.01 rad/s z gyro rate; the expected
0.01 rad yaw change remains relative and is not corrected by gravity.

A 100,000-step, 4 ms stationary propagation test checks all covariance
diagonals for finite positive values and checks matrix symmetry. Additional
tests cover NaN/Inf rejection without state mutation, barometer convergence of
z/vz, zero-rate bias convergence, down-sampling and delayed-buffer timing.
