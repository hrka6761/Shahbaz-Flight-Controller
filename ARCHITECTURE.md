# Shahbaz Flight Controller — Architecture

## 1. Purpose, scope, and status

This document defines the system architecture, layer boundaries, data-flow contracts, and safety constraints for Shahbaz Flight Controller v1 (MVP).

It distinguishes:
- **Target architecture**: the intended design that future implementation and integration must follow.
- **Current implementation**: what the repository actually implements today.

A component or interface existing in source code does **not** mean it is integrated into the boot sequence or ready to control a vehicle. The current firmware boot is deliberately fail-closed; see Section 10.

Authoritative references:
- Product requirements: [PRD](docs/shahbaz_PRD_v1.md)
- Task scope and acceptance criteria: [Task List](docs/TASK_LIST_FlightController_v1.md)
- Progress and evidence: [Task Tracker](docs/TASK_TRACKER_FlightController_v1.md)
- Hardware and wiring: [Hardware Wiring](docs/shahbaz_hardware_wiring_v1.md)

## 2. Product and system boundary

Shahbaz v1 is a quadcopter controlled by an Android application over a direct Wi-Fi link. The flight controller performs stabilization, state estimation, motor control, altitude control, arming checks, and failsafe handling locally. Safe stabilization must not depend on the phone or an Internet connection.

This repository contains the vehicle-side firmware. The Android application is an external peer and is not part of this firmware build.

System boundary:
- **Android application**: pilot input, explicit takeoff/landing requests, connection state, and telemetry display.
- **Wi-Fi link**: packet transport between phone and vehicle. Application framing, authentication, heartbeat, replay protection, and single-controller ownership belong above the opaque platform transport.
- **Flight controller**: validates inputs, estimates vehicle state, runs control and safety policies, and commands actuators.
- **Hardware**: ESP32-S3, sensors, power system, ESCs, motors, and status LEDs.

The controller owns safety decisions when the phone disconnects, sends stale data, or behaves unexpectedly.

## 3. Architectural principles

1. **Fail closed.** Any unresolved startup, sensor, estimator, command, or actuator validity condition must keep the system disarmed or prevent the affected output from being used.
2. **Host first, hardware second.** Portable logic is developed and tested on the Host before target integration. Hardware tests are added where a task requires them.
3. **Explicit boundaries.** Flight logic depends on platform interfaces, not directly on ESP-IDF or FreeRTOS APIs.
4. **Bounded real-time work.** Flight-loop execution, callbacks, queues, and memory use must have known bounds. No runtime heap allocation is permitted in flight-critical paths after initialization.
5. **Typed, timestamped data.** Inter-module messages carry explicit units, validity, and sample time. Stale or invalid data is never silently treated as current.
6. **Single source of truth.** Each requirement, hardware decision, task acceptance criterion, and progress state has one authoritative document.
7. **No implied readiness.** Host test success is not proof of target timing, electrical correctness, HIL readiness, or flight readiness.

PX4 is an architectural reference for concepts such as typed uORB-style publish/subscribe and work queues. Shahbaz is an independent implementation and has no PX4 runtime dependency.

## 4. Layered architecture

The intended dependency direction is from high-level policy toward stable abstractions. Lower layers must not depend on higher-level modules.

| Layer | Repository location | Responsibility |
|---|---|---|
| Product and system configuration | boards/, msg/ | Board constants, message definitions, compile-time configuration |
| Application startup | main/ | Ordered initialization, readiness supervision, fail-closed startup |
| Flight modules | src/modules/ | Sensor management, estimation, control, link policy, Commander, failsafe |
| Middleware | src/middleware/ | Typed topics, work queues, module lifecycle, parameters |
| Drivers | src/drivers/ | Device protocols and conversion of raw data into typed measurements |
| Shared libraries | src/lib/ | Math, filters, calibration, PID, control allocation, reusable utilities |
| Platform contracts | platform/include/shahbaz/platform/ | Hardware-independent time, GPIO, I2C, PWM, storage, RTOS, Wi-Fi, logging interfaces |
| Platform backends | platform/esp32s3/ | ESP-IDF-specific implementations of platform contracts |
| Verification | test/ | Host tests, fakes, integration tests, HIL evidence |

### 4.1 Dependency rules

- src/lib/, message definitions, and portable flight logic must not include ESP-IDF or FreeRTOS headers.
- Drivers may depend on platform contracts and shared libraries. They must not depend on Commander or other high-level flight modules.
- Flight modules may depend on messages, middleware, public driver interfaces, and shared libraries. They must not call ESP-IDF peripheral APIs directly.
- Platform contracts must not depend on drivers, middleware, or flight modules.
- ESP32-S3 backend code implements platform contracts; it must not contain flight policy.
- main/ is the composition root. It wires dependencies and controls startup order; it must not duplicate flight algorithms.
- Modules should communicate through typed messages or narrow interfaces instead of reaching into another module's internal state.

## 5. Intended runtime data flow

The following is the target data flow, not a claim that the complete graph is currently started by app_main().

~~~text
Android application
       |
       | authenticated commands / heartbeat
       v
Platform Wi-Fi packet transport
       |
       v
Wi-Fi Link ---> Manual Control ---> Flight Mode Manager
                                      |
                                      v
IMU / Barometer / ToF ---> Sensors ---> EKF ---> Vehicle state
                                      |             |
                                      |             v
                                      +------> Position / Attitude / Rate control
                                                    |
                                                    v
                                           Control Allocator
                                                    |
                                                    v
                                            PWM / ESC outputs

Commander <--- health, arming conditions, link state, land state
    |
    +---- gates arming and requests safe state / landing
    |
Telemetry topics ---> Wi-Fi Link ---> Android application
~~~

Data freshness and validity must be preserved at every boundary. A consumer must reject data that is unpublished, stale, non-finite, out of range, or inconsistent with the expected coordinate frame.

## 6. Middleware and execution model

### 6.1 uORB-style publish/subscribe

src/middleware/uorb/ provides a fixed-storage, typed, latest-value publish/subscribe core:

- A topic stores a message snapshot and publication generation; it does not allocate memory at runtime.
- A subscription tracks the last generation consumed. Intermediate publications may be coalesced; this is a latest-value interface, not a lossless event queue.
- Sample timestamps are used for freshness checks. Consumers provide the current monotonic time.
- Topic registration uses fixed-capacity storage and stable topic identifiers.
- Message types must be trivially copyable and must define safe initial/invalid values.

Callbacks are synchronous in the current API and must be short and bounded. A callback must not publish to the same topic or modify that topic's callback registration while callback dispatch is locked. The topic API is not ISR-safe unless the injected synchronization implementation explicitly guarantees it. ISR handlers should notify or schedule task-context work instead of publishing through an ordinary topic callback path.

### 6.2 Work queues

src/middleware/work_queue/ defines a fixed-capacity queue (32 task-context items plus a bounded ISR-pending queue) with immediate, delayed, periodic, cancellation and runner-wakeup operations. The current ESP32-S3 composition registers six queues:

- I2c0
- Estimator
- RateControl
- FlightControl
- Comms
- System

Each queue is attached to one FreeRTOS runner task. The ESP32-S3 runner attaches/detaches the queue wakeup, drains due work, and uses a bounded wait. The I2C queue also receives an ESP-IDF portMUX-backed ISR critical-section provider for the MPU6050 data-ready path. Work-item callbacks must remain bounded and non-blocking.

The runner/task graph and primary sensor/control module composition are now wired from main/AppRuntime.cpp. Host tests and cross-compilation verify software behavior and API compatibility, but do not establish target scheduling latency, queue-overrun margins, or worst-case execution time.

### 6.3 FreeRTOS and core affinity

FreeRTOS is the target RTOS. The current AppRuntime creates one runner per queue at priority 10 with configured stack sizes of 4096 bytes (6144 bytes for Comms). All runners currently use no fixed core affinity (-1); no Core 0/Core 1 placement is claimed. Final affinity, priorities and stack sizes must be based on an inventory of ESP-IDF system tasks and measurements of CPU load, latency, stack high-water marks and worst-case execution time on the actual board.

The current ESP32-S3 runner registers with the Task Watchdog and feeds it while draining work and during bounded idle waits. The app_main supervisor also registers after boot and periodically reports runtime statistics. The configured runtime-statistics counter uses esp_timer at 1 MHz and 64-bit counters; the implementation estimates aggregate busy time for each core from its IDLE task. This is not a measurement of a specific control loop's CPU time. In particular, the T8.5 Core 1 control-loop CPU acceptance criterion remains unverified until the final task placement is measured on hardware.

The high-resolution time source is monotonic microseconds (uint64_t), implemented for ESP-IDF with esp_timer_get_time(). FreeRTOS tick resolution must not substitute for high-resolution sample timestamps.

## 7. Sensors, frames, and estimation

### 7.1 Sensor roles

| Device | Intended role | Constraints |
|---|---|---|
| MPU6050 | Primary accelerometer and gyroscope | Calibrate, rotate into vehicle frame, timestamp, and freshness-check samples |
| MS5611 | Barometric pressure and relative altitude | Primary broad-range altitude source; initialize pressure reference and reject invalid pressure |
| VL53L0X | Downward range / height-above-ground (HAGL) aid | Use only while range status, quality, freshness, geometry, and operating range are valid |
| SHT30 | Temperature and humidity telemetry | Telemetry only; not an MS5611 compensation input or arming prerequisite |

The exact sensor revision, electrical connections, pull-ups, address straps, and physical mounting must be verified against the hardware and wiring documents before target activation.

### 7.2 Coordinate and unit conventions

- Local navigation frame: **NED** — North, East, Down; positive local z points down.
- Vehicle body frame: **FRD** — Forward, Right, Down.
- Internal physical quantities use explicit SI units.
- Angles are radians; angular rates are rad/s; distance is metres; velocity is m/s; acceleration is m/s²; pressure is Pa; elapsed/sample time is monotonic microseconds.
- Names, types, and comments must make units explicit where they are not obvious.

Do not mix:
- **z**: local NED vertical position relative to the configured local origin; positive down.
- **Altitude relative to takeoff**: height above the takeoff reference; positive up for user-facing telemetry.
- **HAGL**: height above ground level, derived from the downward range sensor when valid.

A raw downward ToF distance is not altitude relative to takeoff. Any use of ToF as a vertical-position aid must account for the takeoff reference, sensor mounting geometry, vehicle attitude, timestamp alignment, and measurement validity.

### 7.3 Vertical aiding policy

The MS5611 remains the broad-range altitude source while healthy. The VL53L0X is an aid near the ground only when its measurement is valid and fresh. In the overlap region, the estimator should use a continuous, quality-aware transition rather than a hard switch at a nominal range boundary.

Invalid or stale ToF data contributes no measurement update. Invalid barometer data must not be replaced by stale values. If no valid vertical source remains, the estimator must report the state invalid rather than fabricate an altitude. Transition thresholds and noise/quality parameters require measured sensor data and HIL validation.

## 8. Flight control, arming, and failsafe

### 8.1 Control chain

The intended control chain is:

1. Wi-Fi Link authenticates the sole controller and validates packet sequence and heartbeat.
2. Manual Control validates command age, range, sequence, and explicit takeover state.
3. Flight Mode Manager translates accepted pilot intent into bounded setpoints and mode transitions.
4. Estimation supplies validated attitude and vertical state.
5. Rate, attitude, and position controllers calculate bounded torque/thrust demands.
6. Control Allocator maps demands to the configured Quad-X motor order and limits/desaturates outputs.
7. The actuator backend drives ESC signals only after Commander has granted arming and the output path is known safe.

Module code existing in the repository does not establish that this runtime chain is connected.

### 8.2 Commander and arming

Commander is the central policy boundary for arming, disarming, explicit landing requests, health checks, and failsafe state transitions. No other module may bypass its arming decision to activate motor outputs.

Before arming, the implementation must verify all prerequisites specified by the Task List, including required flight sensors, estimator validity, and an authenticated, fresh application heartbeat. SHT30 is telemetry-only and must not block arming. Any failed prerequisite keeps the vehicle disarmed and reports a reason.

The output system must have a defined safe disarmed state from boot. Startup failure, stale actuator command, invalid command, or loss of the arming permit must not leave a motor output active.

### 8.3 Link-loss behavior

The PRD defines the v1 communications policy:

- Do not execute expired commands.
- A short interruption does not immediately trigger landing.
- After more than 3 seconds without a valid application heartbeat, enter the communication-loss state and continue stabilization/altitude hold while allowing reconnection.
- Allow up to 5 minutes for a valid reconnection.
- Reconnection alone does not restore control. Require a deliberate, fresh takeover action and a new command.
- If no valid reconnection occurs within the window, request controlled landing.

Sensor-failure behavior is specified separately in the Task List. It must not be replaced by the communications timer or inferred from the link-loss policy. Every failure path needs an explicit test and safe-state definition.

## 9. Board and hardware configuration

The current board configuration directory is boards/esp32s3_n16r8/. The referenced board listing identifies an ESP32-S3-WROOM-1 N8R2 variant (8 MB flash and 2 MB Quad-SPI PSRAM), but the physical module marking has not yet been confirmed. The current sdkconfig.defaults selects an 8 MB QIO flash profile and Quad-SPI PSRAM with capacity auto-detection; the directory name is retained for compatibility and is not proof of the installed module variant.

**Do not flash until the physical module marking, flash/PSRAM profile and board wiring have been confirmed.** A successful ESP-IDF cross-build does not verify the physical memory configuration.

Documented wiring choices:

| Function | GPIO |
|---|---:|
| ESC outputs 1–4 | 4–7 |
| I2C SDA / SCL | 8 / 9 |
| Green / red status LEDs | 10 / 11 |
| MPU6050 interrupt | 12 |
| VL53L0X XSHUT | 13 (optional) |

These are project wiring assignments, not proof that physical wiring has been measured or verified. Motor order, rotation, IMU orientation, power/BEC arrangement, I2C pull-ups, and sensor addresses require the prescribed hardware checks.

## 10. Current implementation and known gaps

This section distinguishes repository software integration from actual target/HIL readiness.

### 10.1 Implemented software integration

- Portable platform contracts exist for time, GPIO, I2C, PWM, storage, RTOS, Wi-Fi transport and logging.
- ESP32-S3 backends exist for HRT, GPIO, I2C, NVS storage, FreeRTOS task/notification/semaphore operations, portMUX-backed ISR critical sections, LEDC PWM, and the DTLS transport server.
- main/AppRuntime.cpp registers six WorkQueues, starts the corresponding FreeRTOS runners, initializes parameter NVS and the sensor bus, starts the four sensor work items and sensor-health monitor, then composes EKF, land detector, manual-control gate, Commander, FlightModeManager, Position/Attitude/Rate control and the internal control allocator.
- Manual-control parameters MAN_DEAD, MAN_EXPO and MAN_SLEW are loaded from a versioned NVS registry. A schema mismatch applies and persists the defined defaults; any storage/validation error fails startup closed.
- The WorkQueue runners and main supervisor register with the Task Watchdog. Runtime diagnostics collect task stack high-water marks and estimate aggregate busy time for Core 0 and Core 1 from FreeRTOS idle-task runtime counters. During teardown, runner tasks are joined in reverse startup order; a join timeout retains the runner's tracking state and sensor-driver resources rather than deinitializing hardware that a still-running task might access.
- Host tests cover the application manual-control, vehicle-control-mode and internal allocator adapters, including stale data, conscious takeover, disarm reset, and fail-closed behavior for undefined Commander faults.

### 10.2 Deliberately disabled / not yet accepted

- **Physical PWM/ESC outputs are not configured or started.** The LEDC backend and portable PwmOut driver exist, but no ESC frequency, disarmed pulse, idle/max pulse or electrical calibration has been approved. The internal allocator publishes only the ActuatorMotors topic; it does not write GPIO4–GPIO7.
- **Wi-Fi/DTLS is not started from app_main.** The firmware DTLS server and Android transport client exist and passed Host/CI checks, but secure credential provisioning/storage and the application lifecycle composition are not complete. The SoftAP passphrase is not stored in the unencrypted parameter NVS namespace.
- **Arm remains inhibited.** IMU calibration and barometer ground reference are not provisioned. The software must continue to reject Arm while required sensor/estimator health prerequisites are not met.
- **Core affinity is not fixed.** WorkQueue runners use -1 affinity. Per-core runtime statistics are aggregate core-load estimates, not proof of the control loop's Core 1 CPU budget.
- **The physical board variant remains unconfirmed.** The configured 8 MB/Quad PSRAM profile must be compared with the module marking before flashing.
- **No physical HIL has been performed.** Sensor bus, electrical LED/ESC, SoftAP/DTLS/Android, failure-injection on the target, 30-minute dual-core stability, resource margins and telemetry display remain pending.

Consequently, a successful Host build, sanitizer run or ESP-IDF cross-build is evidence only for the tested software and build configuration. It is not evidence of physical wiring, target timing, actuator safety, Wi-Fi interoperability or flight readiness. T8.5 remains open until its HIL criteria and user acceptance are satisfied.

## 11. Verification and safety gates

Development follows test-first, Host-first workflow: Red → Green → Refactor. Each task is accepted only when its own test criteria pass, evidence is recorded, limitations are disclosed, and the user accepts the result where required.

- Host verification: CMake/CTest, GoogleTest, compiler warnings as errors, and ASan/UBSan where supported.
- Hardware verification: target build, electrical inspection, sensor validation, and HIL/bench tests as specified by the Task List.
- Motor/ESC tests defined as bench tests must be conducted **without propellers**.
- Propeller installation and flight testing are prohibited until all required gates G0–G7, independent safety review, and explicit user authorization are complete.
- Passing one task or gate does not waive later acceptance criteria.

See the [Task List](docs/TASK_LIST_FlightController_v1.md) for exact G0–G7 criteria and the [Task Tracker](docs/TASK_TRACKER_FlightController_v1.md) for current evidence and status.

## 12. Architecture change control

A change to a layer boundary, message contract, coordinate convention, sensor role, timing policy, board mapping, actuator behavior, or failsafe policy is an architectural change.

For such a change:
1. Identify the affected requirement and its authoritative document.
2. Update the design record and impacted module documentation.
3. Update or add tests before changing implementation.
4. Verify dependent Host and target builds/tests.
5. Record evidence and remaining risks in the Task Tracker.
6. Obtain explicit user acceptance for task/gate closure where required.

Do not silently change PRD requirements or hardware assumptions in implementation code.
