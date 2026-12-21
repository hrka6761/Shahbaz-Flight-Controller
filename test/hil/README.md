# Hardware-in-the-loop procedures

Record board revision, ESP-IDF version, firmware commit, sensor module revisions, supply arrangement, wiring, test start/end timestamps, and raw logs for every run. Never connect USB and BEC together; isolate ESC power and remove all propellers for any motor bench test.

## T8.1 bring-up checklist

1. With sensor/ESC power disconnected, inspect GPIO wiring and confirm BEC/USB isolation.
2. Measure regulated rail voltage and effective I2C pull-up resistance before connecting modules.
3. Run HRT monotonicity/drift, GPIO ISR latency, I2C scan, NVS write/read after power cycle, and 15-minute watchdog/panic observation.
4. Record discovered addresses and verify optional GPIO13/XSHUT wiring before enabling it.

## T8.2 shared bus run

Start at 100 kHz. Run all four sensor acquisition loops together for at least 30 minutes. Save transaction totals, NACK/timeouts, bus recovery events, MPU sample timestamps, `SensorCombined` period distribution, ToF valid/stale/out-of-range counts, and SHT30 CRC failures. Check the IMU in six orientations against the documented FRD mounting. Only test 400 kHz after documenting rise time, bus capacitance and noise margin. Acceptance thresholds are I2C errors below 0.01%, `SensorCombined` at least 200 Hz, and p99 period jitter below 1 ms.

This file is a procedure, not evidence that the hardware run passed.
