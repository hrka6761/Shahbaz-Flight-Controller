# Sensor Management

## Responsibilities and data flow

This module consumes typed samples and does not include concrete driver headers.
The MPU6050/MS5611/VL53L0X/SHT30 drivers remain responsible for bus transactions,
device-specific decoding, and hardware conversion timing. Their valid messages
are passed to the generic processing classes here.

- `SensorValidators` owns independent `DataValidator` instances for
  accelerometer, gyroscope, barometer, ToF and SHT30 streams. A failure in one
  stream cannot overwrite another stream's health state.
- `VehicleIMU` applies accelerometer and gyro offset/scale and board
  rotation through `sensor_calibration`. It publishes calibrated body-FRD
  rates/specific force, the interval durations, and trapezoidal delta-angle and
  delta-velocity integrals through `SensorCombined`.
- `VehicleAirData` uses the MS5611's already compensated pressure and
  temperature with an explicit caller-selected ground reference. The pressure
  altitude formula is relative to that reference. SHT30 ambient temperature and
  humidity are not inputs to barometric altitude or compensation.

## Validation limits

Default `DataValidatorConfig` uses a 250 ms sample-age limit and a 250 ms
unchanged-value timeout, both strictly exclusive at the limit. `SensorValidatorsConfig`
provides separate value tolerances for accelerometer, gyro, barometer, ToF and
hygrometer streams because their units and quantization differ. Both timeout and
tolerance are configurable per stream. Each validator has fixed storage and no heap use.
`SensorValidators::status(now)` can be called periodically even when a
sensor stops publishing; the stream then becomes unhealthy from freshness alone.
`validate_and_publish()` writes each received sample to its own typed uORB topic,
including `valid=false` when validation rejects the input. The per-stream `poll()`
(or the all-stream `poll_and_publish()`) method also publishes one invalid message
when a stream crosses its freshness/stuck timeout, even when no new sensor sample
arrives; it suppresses repeated invalid publications until the stream recovers.

The built-in broad value limits cover a +/-16 g accelerometer, +/-2000 deg/s
gyro, MS5611 pressure/temperature, VL53L0X configured min/max range and SHT30
temperature/humidity. The ToF path also requires `range_status == 0` and
signal quality in [1,100]. Projects with narrower configured sensor ranges should
supply stricter validation policy rather than widening these limits.

## IMU integration

The first valid sample establishes the integration baseline and emits zero
delta values with a zero interval. Subsequent samples must have matched accel
and gyro timestamps, strictly increasing sample time, and an interval no longer
than 10 ms by default. Delta angle and delta velocity use trapezoidal
integration between the previous and current calibrated samples. Delta velocity
is body-frame specific-force integral; gravity removal and rotation to NED are
the estimator's responsibility. A gap longer than the configured maximum
re-baselines the integrator and emits an invalid combined sample rather than
integrating across missing data.

`process_and_publish()` integrates every high-rate sample but, by default,
aggregates four 1 ms intervals and publishes one `SensorCombined` message every
4 ms (approximately 250 Hz). `publish_interval_us` is configurable. The first
sample establishes the start of the aggregation window; the published
`timestamp_sample` marks that window's start. Invalid input is published
immediately with `valid=false` and clears both integration windows. The caller
owns the WorkQueue cadence; no blocking delay or dynamic allocation is
introduced here.

## Barometric reference

Call `set_ground_reference()` explicitly while the vehicle is known to be
on the ground and the barometer is settled. The API does not infer a takeoff
state. The MS5611 driver already performs PROM-based datasheet temperature
compensation; this module does not apply a second compensation and does not
use SHT30 ambient temperature. A 12 Pa pressure decrease near sea-level
reference corresponds to approximately +1 m altitude; the numerical test
allows 0.2 m tolerance.

## Verification boundary

Host tests cover stale/future/NaN/Inf/out-of-range samples, stuck and dropout
detection under 300 ms, independent stream health, ToF status/range/quality,
90-degree IMU rotation, 1 kHz trapezoidal integration, interval-gap recovery,
barometric reference/altitude and typed uORB publication. No physical hardware
is required for this software task.
