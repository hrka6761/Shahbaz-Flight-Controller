# EKF module

The vertical EKF consumes \`SensorCombined\` on each new IMU epoch and uses
\`VehicleAirData\`, \`DistanceSensor\`, and \`VehicleLandDetected\` as independent
aiding sources. It publishes \`VehicleAttitude\` and \`VehicleLocalPosition\`.
There is no XY position estimate in v1.

## Runtime integration

Construct \`EkfModule\` with the queue registered as
\`WorkQueueId::Estimator\`. The constructor receives the four input topics and
the two output topics. Topic callbacks only schedule the module; \`Run()\`
copies the newest snapshots and advances the estimator only when a new
\`SensorCombined\` sample arrives. Aiding topics therefore cannot advance the
filter on their own or create a second fusion of the same sample.

The owner must keep the queue, clock context and topics alive for the whole
module lifetime. Check \`ready()\` before \`start()\`. Stop sensor publishers
before destroying the module. Every accepted IMU epoch publishes both output
messages, even if their validity flags are false, to prevent stale output
validity from surviving an estimator rejection.

## Frames and output contract

The EKF quaternion maps body-FRD to local NED and is scalar-first \`(w,x,y,z)\`.
Position and velocity use NED down-positive signs; \`VehicleLocalPosition.hagl_m\`
is separately positive up. \`z_m\`, \`hagl_m\`, and their one-sigma uncertainties
have independent validity flags. \`vz\` and \`az\` are reported only when the
relative vertical position has a live aiding source. HAGL is not substituted
for takeoff-relative z.

A fresh barometer measurement remains active across the barometer's configured
validity interval and observes both EKF z and its estimated barometer offset.
ToF contributes to takeoff-relative z only after a valid ground-contact
reference is captured. Before that, a geometrically valid ToF can still provide
HAGL without claiming a local-z reference. If barometer is unavailable and
ToF has no valid ground reference, \`z_valid\` stays false.

## Time alignment and fusion

Input samples are accepted only when their monotonic \`timestamp_sample\` is not
in the future, not stale and within the configured aiding delay. The range
attitude is selected from a fixed-capacity history at or before the range
sample time. Barometer and range heights are forward-compensated to the
current IMU epoch using estimated vertical speed; uncertainty is increased
for delay. This is a bounded first-order compensation, not a full delayed-state
replay or an out-of-sequence EKF update.

Barometer innovations are gated using measurement and state uncertainty.
Rangefinder observations are gated for beam geometry, signal quality,
kinematic consistency, EKF innovation and disagreement with a live barometer.
A cross-source rejection removes ToF's contribution to z but does not discard
an otherwise valid HAGL reading. Range weight fades smoothly from the sensor's
actual published min/max range, with uncertainty inflated as confidence fades;
there is no fixed 2 m switch.

The bias learner updates only when fresh ground-contact and stationary
evidence are present. Each barometer sample timestamp is learned once. Its
temperature slope and pressure/height offset are bounded by configuration.
Ground-effect deadzone is applied to barometric innovation near a valid HAGL
measurement; it does not alter HAGL.

## Limits and verification

Range mounting quaternion, beam vector and sensor-to-body offset must match the
physical installation. The range driver's current min/max distances and
quality are treated as the operational bounds; nominal datasheet range alone
is not enough to validate a real installation. Defaults are conservative
starting values and still require calibration against recorded sensor data.

Host tests cover message freshness, sample de-duplication, sensor outages,
barometric bias learning, ground-effect gating, ToF tilt/offset geometry,
takeoff reference, delayed attitude lookup, kinematic jumps, cross-source
disagreement, the continuous range transition and uORB/WorkQueue publication.
They are software verification, not flight qualification or proof of
terrain-surface continuity. A rangefinder cannot identify a changed surface
that evolves smoothly without a detectable innovation or kinematic anomaly.
