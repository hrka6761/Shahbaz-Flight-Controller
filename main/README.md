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

- **PWM/ESC:** EspPwmTimer and PwmOut are not started or configured. ESC frequency, disarmed pulse and idle/max calibration are not guessed. No motor output is enabled.
- **Wi-Fi/DTLS:** the DTLS server and Wi-Fi link are not started from app_main. Secure credential provisioning/storage and a validated composition/lifecycle adapter remain prerequisites. The SoftAP passphrase is not stored in the unencrypted parameter NVS namespace.
- **Arm:** IMU calibration and the barometer ground reference are not provisioned. The firmware must continue to reject Arm while the sensor/estimator health prerequisites are not met.
- **Core affinity:** WorkQueue tasks currently use no fixed core affinity (-1). Do not claim control-loop Core 1 CPU headroom or absence of network interference before measuring the final ESP-IDF task topology on the actual board.
- **Physical operation:** no ESP32-S3 board, sensor-bus, LED, ESC, Wi-Fi/Android or 30-minute bench test has been run as part of this software work.

## Verification

Latest verification on commit `e27c177c1ad681796aeda966844cb6fdd9756cfe` (GitHub Actions run [52747223109](https://github.com/hrka6761/Shahbaz-Flight-Controller/actions/runs/52747223109)): Host ASan/UBSan CTest **409/409 PASS**, Middleware TSan **41/41 PASS**, and ESP-IDF v5.4.4 ESP32-S3 build, output verification and firmware artifact upload **PASS**. These checks verify software compilation and host behavior only; they do not flash a board or prove physical HIL behavior.

The hardware acceptance procedure is in test/hil/T8_5_boot.md. Until those tests are performed and their logs recorded, T8.5 remains [!] even if all CI jobs pass.
