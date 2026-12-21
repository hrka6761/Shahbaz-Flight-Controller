# PID and Rate Control

`PID` uses derivative-on-measurement, a first-order derivative filter, bounded integral state, output clamping, and conditional integration when output saturation would be driven further. Non-finite input and non-positive `dt` leave internal state unchanged.

`RateControl` computes `Kp*rate_error + integral - Kd*angular_acceleration + Kff*rate_setpoint`. It gates integral growth by error size, stops/resets integral while landed, and accepts directional saturation flags so integration is blocked only when it pushes farther into a limit. Inputs are body FRD rates in rad/s; output is normalized torque per caller configuration.
