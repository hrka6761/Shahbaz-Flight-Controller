# Multicopter Rate Control

`RateControlCore` is the pure three-axis controller. It consumes
calibrated body-FRD rates from `SensorCombined`, `VehicleRatesSetpoint`,
`VehicleLandDetected` and `ControlAllocatorStatus`. Its P/I/FF terms use
rate error; its D term uses a filtered derivative of measured angular rate.
Directional allocator saturation blocks only integral growth farther into the
active limit. `landed == true` resets the integral on every control
step.

`RateControlModule` is a callback-driven `WorkItem` intended to run on
the configured `wq:rate_ctrl` queue. uORB callbacks only schedule the
work item. A new IMU sample is the only event that advances the PID state; a
4 ms periodic wake expires stale inputs even if publishers stop. The module
requires fresh gyro, rate setpoint, allocator status and land state, plus
fresh arming and rate-control mode messages. Invalid/stale data, duplicate or
out-of-order IMU timestamps, invalid `dt`, and time-alignment
mismatch invalidate the torque output and reset controller history.

`control_failure()` exposes the latched freshness/control fault.
`FaultReporter` is required for `ready()` to succeed. It is a non-blocking
handoff to the Commander/health task and is called only on fault-state
transitions, so a runtime instance cannot silently omit the control-failure
path. The recipient should enqueue the event into the Commander context, not
block the rate loop or mutate Commander state concurrently. The
recipient should enqueue the event into the Commander context, not block the
rate loop or mutate Commander state concurrently.

## Output ownership## T9.1 timing instrumentation

`RateControlTiming` records each newly consumed IMU-triggered `Run()` using the monotonic microsecond clock. It uses fixed storage and a dedicated platform critical section for coherent cross-core snapshots. ESP32-S3 uses a FreeRTOS portMUX; Host tests use a mutex-backed fake. The critical section is separate from the I²C ISR lock and is held only while copying or updating the small fixed-size counter set. No C++ atomic implementation or dynamic allocation is required.

The nominal period is 1000 us. Jitter is the maximum absolute deviation of consecutive work-item start intervals from that nominal period. Period overruns count intervals greater than 1000 us; execution overruns count work-item durations greater than 1000 us. The combined overrun counter counts a sample once if either event occurs. Clock regressions invalidate the affected interval and increment the clock-error counter. These measurements are only trustworthy on a correctly configured dual-core target and must be confirmed under the T9.1 physical Wi-Fi stress test.



This module publishes `VehicleTorqueSetpoint` only. It deliberately
does **not** publish `VehicleThrustSetpoint`: collective/vertical thrust
is owned by the altitude/position controller (`T6.3`). Publishing a
zero, held, or fabricated thrust vector from the rate loop could overwrite a
valid collective command on the shared uORB topic. The control allocator consumes
the independently published torque and thrust setpoints.

## Timing, frames and safety

Rates and angular acceleration use rad/s and rad/s² in body FRD. Torque is
normalized and dimensionless until actuator calibration is defined. Timestamps
are monotonic microseconds. The module never arms/disarms, changes motor output,
or decides failsafe actuator behavior. When disarmed or when `rates_enabled`
is false, it resets the integral and publishes an invalid torque snapshot.
A stale gyro or required aiding/control input invalidates torque and reports a
control fault; no previous torque is re-published as valid.

Host tests cover the PID/FF equation, measured-rate D term, derivative filter,
anti-windup for each saturation direction, landed/disarmed reset, invalid and
stale data, timestamp ordering, WorkQueue scheduling, torque publication,
periodic timeout, fault notification and recovery. The tests do not establish
loop latency/jitter on the physical ESP32-S3; that measurement remains part of
the later target bring-up and timing validation.
