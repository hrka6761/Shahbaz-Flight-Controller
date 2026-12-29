# ESC PWM output and safety gate

The driver owns four protocol-independent PWM channels and maps motor indices to the board wiring exactly:

| Motor | GPIO |
|---|---:|
| M1 | GPIO4 |
| M2 | GPIO5 |
| M3 | GPIO6 |
| M4 | GPIO7 |

The ESC signal ground must share the controller ground. The driver does not infer a calibration from the servo tester or from a generic ESC pulse convention.

## Explicit configuration

All values are supplied by the board/system integration; no production defaults are assumed:

- `frequency_hz`: PWM repetition frequency.
- `min_us`: lower pulse bound accepted by the PWM backend.
- `idle_us`: armed zero-command pulse.
- `max_us`: upper active pulse.
- `disarmed_us`: explicit disarmed output pulse.
- `max_age_us`: maximum actuator command age.
- `failsafe_hold_us`: finite interval for which the last valid output may be held after an Armed command becomes invalid or stale.

Initialization rejects zero or inconsistent values, including an unspecified failsafe hold interval. Active normalized motor commands `[0,1]` map from `idle_us` to `max_us`; `min_us` remains an independent hardware bound and is not conflated with `idle_us` or `disarmed_us`.

## Safety behavior

- Boot: configure all four channels and write the explicitly configured `disarmed_us` before marking the driver initialized. A configuration or initial write failure disables all channels and fails initialization.
- Disarmed: write `disarmed_us` on all four channels.
- `lockdown`, `force_failsafe`, or `manual_lockdown`: write `disarmed_us` on all channels.
- Armed + valid + fresh: accept only a complete four-channel mask and finite values in `[0,1]`; apply the mapped pulses.
- Armed + stale, future-dated, incomplete, NaN, or Inf command: reject the command, publish an `ActuatorOutputStatus` fault, and do not consume the invalid values. The periodic `poll(now, armed)` watchdog detects a stopped publisher even when no new actuator frame arrives. The output integration must call it at a bounded cadence. The previous output can persist only for the configured finite `failsafe_hold_us`; after that deadline the driver writes `disarmed_us`. A later valid frame clears the driver fault event.
- PWM backend failure: publish a hardware-failure event, attempt the configured disarmed pulse on every channel, and return `HardwareError`.

The `ActuatorOutputStatus` uORB topic is the observable fault path. Commander integrations subscribe to this topic and call `Commander::handle_actuator_output_status()`; a fault is latched as a failsafe request and sets `ActuatorArmed.force_failsafe`. The latch can only be cleared by a clear event while disarmed.

## Hardware calibration boundary

This module intentionally does not choose a production ESC frequency or pulse calibration. T8.3 must identify the exact ESC model and measure repetition frequency, minimum/maximum pulse widths, and Disarmed/Idle/Active behavior with an oscilloscope or logic analyzer. All motor tests are performed with propellers removed and the frame restrained. Motor direction, propeller handedness, BEC wiring, and physical output mapping remain hardware acceptance items; a Host test cannot prove them.

## Host validation

Mock PWM tests cover GPIO4–GPIO7 mapping, explicit configuration validation, boot output, Disarmed/lockdown behavior, valid command mapping, stale/future timestamps, incomplete masks, NaN/Inf rejection, bounded last-output hold, fault topic publication and recovery, backend failure and channel disable on initialization failure.
