# T8.5 — Boot integration evidence

**Safety:** remove all propellers. Do not energize motor power unless the specific row requires it and the operator has verified the ESC/BEC wiring. Runtime boot leaves PWM/ESC channels unconfigured and does not start Wi-Fi/DTLS. The software paths are integrated behind explicit APIs: `start_pwm_output()` requires a measured ESC profile; `start_wifi_transport()` requires provisioned secure credentials. Neither API is called automatically.

Record firmware commit, ESP-IDF version, board and module revisions, console log, reset reason, task list, CPU runtime statistics, per-task stack high-water marks, queue overruns and allocation counter.

| Stage | Expected evidence | Result |
|---|---|---|
| Boot supervisor / PSRAM | ESP32-S3 identity and required PSRAM profile confirmed; fail-closed on mismatch | pending |
| NVS / parameter schema | NVS opens without erase; schema version checked; MAN_DEAD/MAN_EXPO/MAN_SLEW load or defaults persist; parameter values logged | pending |
| WorkQueue startup | six runners start and attach; every runner registers with TWDT; injected runner failure rolls back prior runners | pending |
| I²C and sensor drivers | MPU6050 interrupt, MS5611, VL53L0X and SHT30 initialize; per-device status and sample freshness logged | pending |
| Module startup order | sensor workers and health monitor → manual-control gate → EKF → land detector → Commander → FlightModeManager → vehicle-control-mode → Position/Attitude/Rate control → internal allocator | pending |
| Failure injection | fail each startup stage and inject a runner-stop timeout; verify all joinable workers stop, timed-out runners remain tracked, sensor drivers are not deinitialized while a runner may still use them, shutdown can be retried, no stale work remains and Arm stays inhibited | pending |
| PWM/ESC output path | after T8.3 calibration only: `PwmOutWorkItem` consumes fresh actuator/arming topics at 1 kHz; four channels start at approved DISARMED pulse, with measured GPIO waveform; no propellers | blocked — calibration/HIL unavailable; API is present but output path is not started |
| Wi-Fi/DTLS and Android | after T8.4 secure provisioning: `start_wifi_transport()` starts the authenticated Android session; wrong-PSK/plaintext/replay/tamper rejection and reconnect | blocked — secure provisioning and physical radio test unavailable; API is present but service is not auto-started |
| Task Watchdog | all required WorkQueue and supervisor tasks registered; induced hang is reported; reset policy verified against the physical actuator path | pending |
| CPU and stack | 30-minute run; both-core busy time; each task stack margin ≥25%; control-loop Core 1 CPU <65%; no stack overflow or watchdog reset | pending — requires physical board and final core/task measurements |
| Heap and queue behavior | allocation counter shows zero flight-path allocation after boot; queue overruns/drops recorded | pending — requires target instrumentation and 30-minute run |
| Live telemetry | valid altitude, flight time, link/RSSI and required sensor fields visible in the Android client | blocked — Wi-Fi/DTLS is not started |

## Current host-side software coverage

Host CI covers manual-control expiry/takeover, control-mode selection, allocator freshness/disarm reset, PWM WorkItem freshness/Disarm/shutdown behavior, Wi-Fi topic bridging/per-peer telemetry, module unit tests and the existing closed-loop controller pipeline. The latest candidate CI run `52765542747` passed Host ASan/UBSan, TSan and ESP-IDF v5.4.4 build. Host tests do not emulate the ESP-IDF task scheduler, physical sensors, electrical output waveforms, radio link or two-core CPU contention.

Do not mark any physical row PASS from a GitHub Actions build. T8.5 remains `[!]` until hardware evidence has been collected and reviewed.
