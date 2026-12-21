# Multicopter Position Control

The initial controller implements NED-down altitude/vertical-speed control, a bounded hover-thrust-based vertical output, tilt-limited attitude quaternion generation, and a timed spoolup/takeoff/ramp/flight state machine. Increasing altitude setpoint (more negative NED z) commands negative vertical speed. Horizontal stick input is represented only as tilt; there is no horizontal position hold.

Hover thrust and limits are configuration values, not calibrated flight parameters. Linkage to parameter updates and closed-loop plant validation are still required.
