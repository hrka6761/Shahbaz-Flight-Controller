# VL53L0X distance-sensor driver

This driver targets the **ST VL53L0X silicon** at its default 7-bit I²C address `0x29`. The board-level wiring document currently identifies the chip family, but not the breakout-board vendor/revision. The driver therefore does not assume a vendor-specific breakout layout.

## Silicon identification

Before sending configuration writes, the driver probes the ST reference registers documented in the VL53L0X datasheet (DS11555, Table 5):

| Register | Expected reset value |
|---|---:|
| `0xC0` — model ID | `0xEE` |
| `0xC1` — module type | `0xAA` |
| `0xC2` — revision ID | `0x10` |

The implementation currently supports the reference revision `0x10`. A mismatched model/type or unrecognized revision fails closed before sensor configuration. The board vendor and physical module revision still need to be recorded when the actual module is inspected.

## Runtime model

`VL53L0X::initialize_step()` performs bounded phases of the ST register initialization, reference-SPAD setup, tuning configuration, interrupt setup, and VHV/phase reference calibration. It never waits in a delay loop. A caller re-schedules the next phase when it receives `Status::Busy`.

`VL53L0X::start_single_shot()` triggers one ranging operation. `poll_measurement_ready()` polls the device status register over I²C, so no connection to the module's GPIO1/INT pin is assumed. `read_measurement()` reads the result block and clears the interrupt latch.

`VL53L0XWorkItem` runs the sequence on a WorkQueue:
- 1 ms polling interval for data-ready;
- 100 ms default measurement timeout;
- 33 ms interval between single-shot measurements;
- invalid publication on NACK, timeout, invalid status, weak return signal, out-of-range value, or stale data;
- no previous distance is copied into an invalid sample.

The `DistanceSensor` message carries metres, sample/publish timestamps, `range_status` and `signal_quality`. The range status uses the ST API convention (0 = valid, 1..5 = error classes, 255 = no update). Device status codes are normalized conservatively from `RESULT_RANGE_STATUS`; Sigma estimation is not implemented in this driver yet, so the driver does not synthesize the ST PAL Sigma-Fail status. Signal quality is a normalized return-signal indicator derived from the sensor's Q9.7 return-signal rate, not a calibrated probability; the validity floor corresponds to the ST default 0.25 MCPS signal-rate limit.

## XSHUT

XSHUT is optional. The driver only configures the supplied GPIO when a GPIO backend is explicitly passed to its constructor; a driver constructed without GPIO never accesses GPIO13. The WorkItem performs a low/release power-up sequence only in that explicitly enabled configuration. GPIO1/INT is unused. The wiring assignment of XSHUT to GPIO13 remains subject to physical-board confirmation.

## Validation scope

Host tests use a deterministic Mock I²C/GPIO backend and cover identity, unsupported revision, status mapping, unit conversion, quality and range validation, stale timestamps, NACK, timeout, WorkQueue scheduling, uORB publication, optional XSHUT, and restart after reset.

These tests do not replace HIL checks. On the physical module, confirm the register identity, XSHUT wiring (if used), effective sample period and range performance over representative surface colours and ambient-light levels. The nominal ~2 m figure is not a hard software cutoff.
