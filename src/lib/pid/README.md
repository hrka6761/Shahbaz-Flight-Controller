# PID and Rate Control

## Scalar PID

`PID` uses proportional error, integral of error, and derivative-on-measurement. The derivative may be filtered with a first-order time constant. Integral and output bounds are inclusive. Conditional integration blocks only an integral change that would drive farther into an output limit; an opposite-sign error can unwind the integral.

`configure()` accepts only finite gains/limits, a non-negative derivative time constant, and ordered integral/output bounds. An invalid configuration is rejected without changing the accepted configuration or controller state. `reset()` clears integral/derivative history and places the output at the bounded neutral value.

Invalid samples and non-positive `dt` leave the scalar controller's state/output unchanged. Intermediate calculations use wider precision and the output is always clamped to the configured finite range.

## Three-axis rate control

`RateControl` computes, per FRD axis:

`Kp * (rate_setpoint - measured_rate) + integral - Kd * angular_acceleration + Kff * rate_setpoint`

Inputs are body FRD rates in rad/s; output is normalized torque per caller configuration. Integral growth is reduced for large rate errors, reset while landed, and blocked when either allocator feedback or the controller's own torque clamp indicates that the proposed integral update would drive farther into saturation. Integral updates are independent per axis.

`RateConfig` requires finite gains and positive finite `max_rate_error` and `max_torque`. Invalid configuration is rejected without replacing the active configuration or integral state. Non-finite inputs and non-positive `dt` produce a zero output without changing integral state.
