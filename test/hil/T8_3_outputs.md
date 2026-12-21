# T8.3 — ESC and status LED bench record

**Do not install propellers.** Before connecting ESC power, verify USB is disconnected whenever the single BEC feeds the board, the other three ESC red wires are isolated, and all grounds are common. Keep PWM disabled at boot and reset.

| Check | Expected | Measured / evidence |
|---|---|---|
| GPIO4/5/6/7 mapping | M1/M2/M3/M4 | pending |
| PWM frequency and min/max pulse | ESC manufacturer specification | pending |
| boot/reset/disarmed output | no unintended motor command | pending |
| Idle and active commands | scope trace attached | pending |
| Motor rotation (M1 CW, M2 CCW, M3 CCW, M4 CW) | verify each without propeller | pending |
| LED 10/11 and transistor circuits | heartbeat good/lost pattern | pending |
| BEC rail and current capacity | measured with suitable load | pending |

Record board/ESC IDs, meter/scope IDs, firmware commit, raw traces, and operator. Do not mark accepted until every row has measured evidence.
