# Multicopter Land Detector

The land detector is a time-qualified classifier. It publishes four independent
status signals in \`VehicleLandDetected\`:

- \`ground_contact\`: low absolute vertical speed and low achieved-thrust proxy;
  a valid near-ground ToF/HAGL sample is an additional condition.
- \`maybe_landed\`: \`ground_contact\` has been stable, angular rate is below the
  configured limit and achieved thrust is near its minimum.
- \`landed\`: \`maybe_landed\` has remained stable for a further dwell period.
- \`freefall\`: accelerometer specific-force magnitude is near zero for its own
  dwell period. This timer is independent from the contact/landing state chain.

## Timing and hysteresis

The default contact confirmation is 100 ms with valid ToF. When ToF is missing,
stale, invalid, low-quality or out of range, contact confirmation uses the
longer 500 ms fallback and does not claim a near-ground measurement. The
default \`maybe_landed\` and \`landed\` dwell periods are 500 ms and 1 s. Each
state starts its own timer only after the previous state has passed its dwell
period. A disturbance resets the affected timer; short rotation or thrust
spikes cannot preserve partial landing time. Timers use monotonic microseconds
and have no timestamp-zero sentinel.

A repeated sample timestamp does not advance hysteresis. Future-dated,
out-of-order, invalid or stale core input clears the detector state and
publishes an invalid output. A ToF-mode change restarts the contact dwell so
loss of the range return cannot inherit the shorter ToF confirmation.

## Inputs and runtime module

\`LandDetectorModule\` subscribes to:

- \`VehicleLocalPosition\` for valid NED vertical speed and EKF HAGL;
- \`ControlAllocatorStatus\` for \`achieved_thrust\`;
- \`SensorCombined\` for body angular-rate and specific-force magnitudes;
- \`DistanceSensor\` for raw ToF freshness, RangeStatus, signal quality and
  configured min/max range validation.

The allocator currently defines \`achieved_thrust\` as the mean post-slew motor
command normalized to [0,1]. It is a thrust proxy, not a force sensor or a
calibrated physical thrust measurement. The detector thresholds therefore
need to be calibrated against the actual motor/ESC command curve before
flight use.

The module schedules on the supplied flight-control WorkQueue. Topic callbacks
only wake the item; a 5 ms periodic wake also expires state if producers stop
publishing entirely. Each run validates input ages and inter-source timestamp
skew, then publishes \`VehicleLandDetected\`, including invalid snapshots after
timeouts. The owner must quiesce producers before stopping/destroying the
module and keep topics, queue and clock alive for its lifetime.

## Safety boundary

This module only classifies the vehicle state. It never disarms, changes motor
setpoints or cuts actuator output. Commander remains responsible for the
disarm decision, and must apply the appropriate mode, command and safety
conditions before acting on \`landed\`. A false or stale land-detection message
must not be treated as an actuator command.

Host coverage includes 30-second hover rejection, exact transition boundaries,
ToF/no-ToF timing, ToF loss, disturbance reset, independent freefall, stale and
future timestamps, repeated/out-of-order samples, invalid configuration,
uORB callback scheduling, periodic timeout publication and callback-capacity
failure. These tests verify software behavior; they do not calibrate motor
thrust thresholds or qualify landing performance on physical hardware.
