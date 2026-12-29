# EKF height aiding sources

## Barometer

\`BaroHeightAid\` validates \`VehicleAirData\`, requires a fresh
sample, checks pressure and temperature bounds, and converts its positive-up
relative altitude into NED down-positive z. A scalar innovation gate uses the
measurement variance and predicted vertical-position variance.

\`HeightBiasEstimator\` learns only while both \`ground_contact\`
(or \`landed\`) and an independent stationary condition are true. It bounds the
absolute height correction and temperature slope, rejects large residuals,
and updates once per unique sample timestamp. The temperature reference is
captured on the first eligible sample.

Near the ground, a configured deadzone suppresses small barometric innovations
and increases measurement variance. It never rewrites the ToF HAGL value.

## Rangefinder / ToF

\`RangefinderHeightAid\` transforms the configured sensor beam from
sensor-FRD to body-FRD and then to local NED using the mounting and vehicle
quaternions. The corrected vertical HAGL includes the sensor's body-frame
offset. Measurements are rejected when stale, future-dated, invalid, too
low-quality, outside the driver's min/max range, or outside the allowed
downward field of view.

A valid HAGL is independent of a takeoff-relative z reference. A ground-contact
sample captures \`hagl_takeoff_ref\`. Subsequent relative height is
\`z_tof_rel = hagl_takeoff_ref - hagl_current\`, with NED down-positive sign:
climbing gives a negative value. A kinematic gate compares changes with the
estimated vertical speed; a rejected jump invalidates that returned HAGL and
relative-z sample. A long gap resets the kinematic comparison history but does
not silently invent a new takeoff reference.

Range contribution to z fades with a smoothstep derived from the driver's
current min/max distance. Its variance is scaled by the inverse squared weight,
so poor confidence contributes less. There is no special-case 2 m threshold.
If the surface return remains geometrically plausible but disagrees with a
fresh barometric estimate, the relative-z aid is rejected while HAGL remains
independently available.

## Timing and configuration

\`EkfEstimator\` consumes each range/barometer timestamp once. It uses the latest
stored attitude at or before the ToF sample timestamp, then applies bounded
vertical-speed compensation to align the observation to the current IMU epoch.
The delay contribution is included in measurement variance. This is a
first-order time alignment rather than full EKF rewind/replay.

Installation-specific sensor quaternion, beam vector, offset, quality
threshold, range limits and noise must be calibrated from the actual breakout,
driver configuration and recorded measurements. Default constants in this
repository are software starting points, not hardware qualification limits.
