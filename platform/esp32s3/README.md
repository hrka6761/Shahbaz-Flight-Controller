# ESP32-S3 platform backend

This directory contains the ESP-IDF v5.4.4 implementations of the hardware-independent contracts in `platform/include/shahbaz/platform`. The current app composition is in `main/AppRuntime.cpp`; successful compilation is not physical board acceptance.

| Contract | Implementation | Current policy / limitation |
|---|---|---|
| HRT | `EspHrt.cpp` uses `esp_timer_get_time()` | Monotonic microseconds; FreeRTOS ticks are not used as flight timestamps. |
| RTOS | `EspRtos.cpp/.hpp` | FreeRTOS tasks, mutexes, binary semaphores, notifications and ISR-safe notification; WorkQueue runners attach/detach wakeups and join on shutdown. |
| I2C | `EspI2cBus.cpp/.hpp` using the ESP-IDF `i2c_master` driver | GPIO8/9, 100 kHz, fixed handles for MPU6050, MS5611 (0x77/0x76), VL53L0X and SHT30 (0x44/0x45). Internal pull-ups are disabled by AppRuntime; measure actual pull-ups/rise time before selecting a different policy or 400 kHz. |
| GPIO/ISR | `EspGpio.cpp/.hpp` | GPIO10/11 status LEDs, GPIO12 IMU interrupt and GPIO13 only for optional XSHUT. The current AppRuntime deliberately does not pass GPIO13 to the VL53L0X driver until that wiring is verified. ISR callback call-graph/IRAM behavior still needs target validation. |
| Storage | `EspNvsStorage.cpp/.hpp` | NVS namespace `shahbaz_params`; no automatic erase on init failure; parameter writes/commit are rejected while armed. This is not a secure Wi-Fi secret store. |
| PWM | `EspPwmTimer.cpp/.hpp` using LEDC | GPIO4–GPIO7 bounded channels with caller-supplied frequency and pulse limits. `PwmOutWorkItem` consumes fresh actuator/arming topics at 1 kHz; `AppRuntime::start_pwm_output()` is explicit opt-in and receives a measured ESC `Config`. No calibration is embedded and runtime startup never enables PWM automatically. |
| Wi-Fi | `DtlsServer.cpp/.hpp` | WPA2 SoftAP, UDP and endpoint-bound DTLS 1.2 sessions using DHE-PSK/AES-128-GCM/SHA-256 and RFC 3526 group 14; cookies and DTLS anti-replay; no plaintext fallback. `AppRuntime::start_wifi_transport()` starts it only after an external secure provisioner supplies credentials; `app_main` does not start it automatically. |

## Runtime composition and safety gates

The T8.5 application runtime registers six fixed-capacity WorkQueues and their FreeRTOS runners, initializes parameter NVS and I2C, starts the four sensor work items and sensor-health monitor, then composes EKF, land detection, manual-control validation, Commander, FlightModeManager, vehicle-control-mode publication, Position/Attitude/Rate control and the internal control allocator. The WorkQueue runner and supervisor tasks use the Task Watchdog. Startup is fail-closed and shutdown retains driver resources if a runner cannot be joined.

T9.1 software configuration pins `wq_rate` to Core 1 and the I2C, estimator, flight, communications and system runners to Core 0. Wi-Fi/LwIP/DTLS task affinity is configured for Core 0. This is the intended topology, not proof of actual task placement, timing or CPU margin; those must be recorded on the physical ESP32-S3.

The following paths remain intentionally gated:

- **PWM/ESC:** the driver and 1 kHz WorkItem are integrated and Host-tested, but output channels remain unconfigured until T8.3 measures and approves the ESC protocol, frequency, safe pulse values, motor mapping and power arrangement. The explicit `start_pwm_output()` API is not called during boot.
- **Wi-Fi/DTLS:** the server and application bridge are integrated; `start_wifi_transport()` requires a cryptographically random passphrase from a secure external provisioner. The secret is not hard-coded or stored in ordinary parameter NVS. The API is not invoked during boot, and physical Android↔ESP32-S3 interoperability remains a separate T8.4 HIL gate.
- **Arm:** IMU calibration, barometer ground reference and Commander health conditions remain mandatory. No safety gate is bypassed.
- **Sensor wiring:** XSHUT GPIO13 is not driven by AppRuntime until the exact sensor breakout and connection are verified. Internal I2C pull-ups are disabled by default to avoid silently paralleling unknown module pull-ups.

The official Android client is merged in `hrka6761/Shahbaz-Android-Controller` (merge commit `66016cce1eeaa0c23cfa3c001a41d915f9db0ce6`). Android CI run `52717129994` passed Kotlin compile/unit/lint/assemble and cross-library Host DTLS 1.2 handshake plus encrypted application-data exchange against the pinned Espressif Mbed TLS source. This does not prove radio interoperability or field range.

## Verification boundary

Host ASan/UBSan, middleware TSan and ESP-IDF cross-build jobs validate source behavior and target compilation. They do not measure sensor-bus electrical behavior, PWM waveforms, motor direction, BEC integrity, RF performance, actual task affinity, board boot, CPU/stack margin or flight characteristics. Record all physical results under `test/hil/`; do not convert pending hardware rows to PASS from CI alone.
