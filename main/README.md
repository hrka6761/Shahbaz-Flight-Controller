# Firmware boot integration (T8.5)

## Current software composition

The ESP-IDF app_main() owns a static-lifetime AppRuntime and remains a supervisor. The runtime currently performs these software steps:

1. Configure the two status LED GPIOs to their safe boot-off state; create and register the six fixed-capacity WorkQueues and their FreeRTOS runners.
2. Require the selected PSRAM profile, initialize parameter NVS and load the versioned manual-control parameters MAN_DEAD, MAN_EXPO and MAN_SLEW.
3. Initialize I²C0, initialize the MPU6050 and start the MPU6050, MS5611, VL53L0X and SHT30 work items plus sensor-health validation.
4. Start manual-control validation, EKF, land detector, Commander, FlightModeManager, vehicle-control-mode publication, Position/Attitude/Rate control and the internal control allocator.
5. Periodically report FreeRTOS task stack high-water marks and CPU busy-time estimates for both cores. WorkQueue tasks and the main supervisor register with the Task Watchdog.

All module objects and topic storage have static/fixed lifetime. Startup is fail-closed: a required initialization or subscription failure stops the runtime and rolls back started modules and runners. Shutdown checks each runner join; if a task does not stop within the timeout, the runtime retains its driver resources and refuses to deinitialize a sensor that a still-running worker could access. The failed runner remains tracked so shutdown can be retried. The MPU6050 interrupt path and the I²C WorkQueue use the ESP-IDF portMUX-backed ISR critical-section contract rather than assuming Xtensa pointer/bool atomics are lock-free.

## Deliberately disabled pending hardware acceptance

- **PWM/ESC:** `PwmOutWorkItem` consumes `ActuatorMotors` and fresh `ActuatorArmed` at 1 kHz on `wq_rate`. `AppRuntime::start_pwm_output(Config, armed_state_max_age_us)` is an explicit opt-in and accepts only a caller-supplied, measured/approved ESC profile. Neither `app_main()` nor normal runtime startup calls it. No default frequency or DISARMED/IDLE/ACTIVE pulse calibration is guessed. Stop requests the calibrated safe pulse and disables every channel; a failed disable remains tracked for retry. The LEDC backend rejects pulse limits that cannot fit in one PWM period.
- **Wi-Fi/DTLS:** `WifiLinkTopicBridge` and `WifiTelemetryWorkItem` are composed into `AppRuntime`; `AppRuntime::start_wifi_transport(WifiCredentialsView, port)` explicitly starts the provisioned WPA2/DTLS service and telemetry path. It is not called automatically by `app_main()` because no approved secure credential provider exists yet. The passphrase is not hard-coded or stored in the ordinary parameter NVS namespace. Shared telemetry is broadcast, while RSSI/quality is sent only to its authenticated peer.
- **Arm:** IMU calibration and the barometer ground reference are not provisioned. The firmware must continue to reject Arm while the sensor/estimator health prerequisites are not met.
- **Core affinity (T9.1 software setup):** `wq_rate` is pinned to Core 1; I²C, estimator, flight, communications and system runners are pinned to Core 0. ESP-IDF Wi-Fi, LwIP and the DTLS application worker are configured for Core 0. This is the intended software placement; actual task placement, Core 1 headroom and timing under RF load still require target measurements.
- **Sensor bus:** internal I²C pull-ups are disabled by default until the total external pull-up network and rise time are measured. GPIO13/XSHUT is not driven until the actual VL53L0X breakout wiring is verified; the I²C backend reserves both documented strap addresses for MS5611 and SHT30.
- **Physical operation:** no ESP32-S3 board, sensor-bus, LED, ESC, Wi-Fi/Android or 30-minute bench test has been run as part of this software work.

## Verification

Latest verification of the T8.5 software integration: commit `e447d2e6549370a0d67fbdda86b1f7a3c21ae3fd`, GitHub Actions run [52765542747](https://github.com/hrka6761/Shahbaz-Flight-Controller/actions/runs/52765542747): Host ASan/UBSan CTest, Middleware TSan, and ESP-IDF v5.4.4 ESP32-S3 build/verify all **PASS**. Host suite includes the PWM WorkItem and peer-scoped Wi-Fi bridge tests. These checks verify software behavior and target compilation only; they do not flash a board or prove physical HIL behavior.

The hardware acceptance procedure is in `test/hil/T8_5_boot.md`. Until those tests are performed and their logs recorded, T8.5 remains `[!]` even if all CI jobs pass.

## T9.1 rate-loop instrumentation

The RateControl WorkItem records fixed-storage timing data only when it consumes a new IMU sample. The expected period is 1000 us (the configured MPU6050 sample rate). Jitter is the maximum absolute difference between consecutive RateControl Run() start times and that nominal period. A period overrun is a start interval greater than 1000 us; an execution overrun is a Run() duration greater than 1000 us. The combined overrun counter increments once per sample if either condition occurs.

The 10-second supervisor report includes sample count, latest period, maximum jitter, maximum execution time, period/execution/combined overrun counts, monotonic-clock errors, per-core CPU busy time, task stack high-water marks and each sensor driver's I²C error count. These counters are cumulative from boot; use a clean boot for each baseline/stress trial.

The DTLS server remains disabled until secure credential provisioning and T8.4/T8.5 integration are accepted. PWM/ESC remains disabled until measured ESC calibration is approved. T9.1 software tests do not bypass either gate and do not constitute a physical HIL pass.


Latest verification on commit `e27c177c1ad681796aeda966844cb6fdd9756cfe` (GitHub Actions run [52747223109](https://github.com/hrka6761/Shahbaz-Flight-Controller/actions/runs/52747223109)): Host ASan/UBSan CTest **409/409 PASS**, Middleware TSan **41/41 PASS**, and ESP-IDF v5.4.4 ESP32-S3 build, output verification and firmware artifact upload **PASS**. These checks verify software compilation and host behavior only; they do not flash a board or prove physical HIL behavior.

The hardware acceptance procedure is in test/hil/T8_5_boot.md. Until those tests are performed and their logs recorded, T8.5 remains [!] even if all CI jobs pass.
