# Math library

## Responsibility and scope

`mathlib` provides fixed-size single-precision vectors, matrices, quaternion/DCM conversions, scalar helpers, filters, slew limiters and sample integrators. It has no heap allocation and no dependency on ESP-IDF, FreeRTOS or other flight modules.

## Conventions and formulas

- `Vector3f` stores three components in the caller's documented frame. `Matrix` uses row-major indexing.
- `Quatf` is scalar-first `(w,x,y,z)` and uses active ZYX roll-pitch-yaw rotations. Euler inputs/outputs are radians. Pitch extraction uses `atan2(sin(pitch), hypot(m00, m10))` so it remains accurate near, and finite at, the ±90° gimbal-lock boundary.
- `AlphaFilter` uses `alpha = dt / (tau + dt)` and `y += alpha * (x-y)`. `dt` and `tau` are seconds.
- `BiquadFilter` / `NotchFilter` use normalized RBJ notch coefficients configured from sample rate, center frequency and Q, all in Hz except dimensionless Q.
- `Integrator::put(rate, dt)` returns the trapezoidal increment. The first valid sample uses a rectangular increment because no previous sample exists. `IntegratorConing::put(rate, dt)` returns the current increment plus the accumulated coning correction `0.5 * (sum_of_previous_raw_deltas + previous_raw_delta/6) × current_raw_delta`. This is the per-sample form of the accumulated coning term used by PX4. Its history belongs to one integration batch; call `reset()` at each batch boundary.
- `SlewRate<float>` limits units per second; `SlewRateYaw` uses the shortest wrapped radian difference.

## Invalid inputs and numerical limits

All operations use `float`; no `double` is used in the fast math path. Quaternion normalization resets invalid/near-zero values to identity and reports failure. Filters preserve their last valid output when a sample or time step is invalid. Nonpositive integration/filter time steps do not divide by zero. `wrap_pi` maps finite angles to `[-pi, pi)` and returns non-finite inputs unchanged. Matrix indexing is unchecked, so callers must use compile-time-valid row and column indices.

## Dependencies and tests

The only dependencies are the C++17 standard library. Host tests are in `test/unit/mathlib_test.cpp` and cover vector/matrix operations, quaternion/DCM round trips over an Euler grid, gimbal lock, zero quaternion, NaN/Inf, filters, notch attenuation, slew limits, trapezoidal integration and coning correction. Run them with the CMake/CTest commands in `cmake/README.md` after installing a Host compiler.
