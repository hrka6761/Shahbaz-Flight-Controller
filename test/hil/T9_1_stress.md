# T9.1 — Dual-core propeller-free bench stress record

**Software preparation: COMPLETE. Physical HIL acceptance: NOT RUN / BLOCKED.** CI run [52892023852](https://github.com/hrka6761/Shahbaz-Flight-Controller/actions/runs/52892023852) on code commit `132dbf68edcaa3871b38cd11a394605bc9a4d1d5` passed Host ASan/UBSan CTest (427/427), Middleware TSan (45/45), and ESP32-S3 ESP-IDF v5.4.4 Build/Verify/Artifact Upload. The synchronized code retains the latest T8.5 safety gates; this CI validates software behavior and target compilation only, not physical timing or motor outputs.

## 1. Mandatory prerequisites and safety

Do not start this HIL run until all of the following are true:

- T8.5 application integration has been accepted on the exact firmware revision under test.
- T8.3 has measured and approved the ESC frequency, minimum/idle/maximum/disarmed pulse calibration, GPIO mapping, motor direction and safe power arrangement.
- T8.4 has passed its authenticated SoftAP/UDP/DTLS hardware checks. Both test clients must use the approved authenticated protocol; do not generate raw or unauthenticated control traffic.
- The physical ESP32-S3 module marking, flash/PSRAM profile, sensor mounting, IMU calibration and barometer ground reference are confirmed.
- The Commander health checks permit Arm normally. **Never bypass Arm inhibition, calibration checks, the failsafe state machine, PWM output gates or the disarm path for this test.**
- Remove every propeller, restrain the frame securely, keep people and loose objects clear of the motor plane, and provide an independent power cutoff within reach.
- Follow the board/ESC power arrangement recorded in T8.3. Never connect USB and an ESC BEC in parallel; isolate unused ESC red wires as required by that approved wiring plan.

If a prerequisite is missing, record the test as BLOCKED and do not apply motor power.

## 2. Target topology to verify

The T9.1 software configuration establishes this intended partition:

| Workload | Intended core |
|---|---:|
| Rate-control WorkQueue (attitude, rate, allocator work items) | Core 1 |
| I²C, estimator, flight, communications and system WorkQueues | Core 0 |
| ESP-IDF Wi-Fi driver task | Core 0 |
| LwIP TCP/IP task | Core 0 |
| DTLS application worker (when securely provisioned and started) | Core 0 |

Confirm the actual running task topology in the target diagnostics before interpreting a timing result. A compile-time Kconfig setting or task-creation argument is not proof that the task is running on the expected core. Record all task names, affinities and priorities that can be observed.

The DTLS worker and radio remain intentionally unstarted until the secure provisioning and T8.4/T8.5 gates are accepted. Do not remove those gates to run T9.1.

## 3. Measurement definitions

Rate-control timing is recorded when the RateControl WorkItem consumes a new IMU sample:

- Nominal period: **1000 us**, matching the configured MPU6050 1 kHz output data rate.
- Sample period: difference between consecutive RateControl WorkItem start timestamps.
- Maximum jitter: maximum of `abs(sample_period_us - 1000)`.
- Period overrun: a sample period greater than 1000 us.
- Execution overrun: one RateControl WorkItem execution taking more than 1000 us.
- Combined overrun count: increments once per sample if either a period or execution overrun occurs.
- Clock error: a backwards or unrepresentable monotonic-clock interval.

The 10-second supervisor log reports the latest period, sample count, maximum jitter, maximum execution duration, period/execution/combined overruns, clock errors, CPU busy percentage per core, stack high-water marks, and cumulative error counts for the MPU6050, MS5611, VL53L0X and SHT30 drivers.

All timing counters are cumulative from boot. Use a fresh boot for each baseline or stress trial; do not compare two phases from a single boot as though the counters were reset.

## 4. Software-only checks (available before hardware)

The Host regression suite must verify:

1. All six positive/negative Quad-X allocation sign patterns reach the expected GPIO4–GPIO7 channels through the PwmOut mapping.
2. A Disarm update drives all four mock channels immediately to the explicitly configured disarmed pulse.
3. Timing metrics measure start-to-start jitter, execution duration, both overrun types, clock regression and invalid nominal-period handling.

These tests verify software mapping and accounting only. They do not prove physical pin assignments, ESC calibration, motor spin direction, PWM signal integrity, or ESP32-S3 timing.

## 5. Physical test sequence

Use a separate cold boot and log for each baseline/stress trial.

### A. Baseline

1. Confirm all prerequisites and the no-propeller/secured-frame state.
2. Boot the approved firmware and allow the sensor and estimator states to stabilize.
3. Keep the authenticated network idle; do not Arm until Commander reports all normal Arm prerequisites satisfied.
4. Record at least 60 seconds of timing snapshots and the corresponding serial log.
5. Record Core 0/Core 1 busy percentages, every WorkQueue stack margin, and the four I²C driver error counters.

### B. Wi-Fi and second-client stress

1. Cold boot the same firmware revision and repeat the safe setup.
2. Connect the authorized primary Android client. Keep its authenticated session alive.
3. Apply sustained, measured bidirectional Wi-Fi/DTLS traffic using the approved test client. Record offered and received packets per second, payload size, total bytes and packet loss; do not describe traffic merely as “heavy”.
4. While traffic is sustained, have the second authorized test client repeatedly attempt a connection and control-lease claim. Confirm it cannot take control from the current owner.
5. Keep the traffic active for at least 60 seconds after warm-up. Save every 10-second diagnostic snapshot and the raw serial log.

### C. Six-axis correction and output mapping

Perform this only after the Arm prerequisites and T8.3 output calibration are accepted, with all propellers removed and the frame secured.

For each positive/negative roll, pitch and yaw disturbance, record:

- commanded/measured body-FRD attitude or angular-rate direction;
- the corresponding `VehicleTorqueSetpoint`;
- the resulting `ActuatorMotors` values;
- measured PWM pulse widths on GPIO4, GPIO5, GPIO6 and GPIO7;
- the change from the same-thrust baseline.

The following table defines motor-command signs for **positive/negative allocator torque demand**, not a direct rule that positive physical frame tilt must produce the same sign. The controller's correction direction must be interpreted using the measured body-FRD state and the actual torque/setpoint logs.

| Allocator demand | M1 / GPIO4 | M2 / GPIO5 | M3 / GPIO6 | M4 / GPIO7 |
|---|:---:|:---:|:---:|:---:|
| Roll + | + | − | + | − |
| Roll − | − | + | − | + |
| Pitch + | − | − | + | + |
| Pitch − | + | + | − | − |
| Yaw + | + | − | − | + |
| Yaw − | − | + | + | − |

Compare the measured PWM deltas to this matrix and the approved physical motor map (M1 front-left/CW, M2 front-right/CCW, M3 rear-left/CCW, M4 rear-right/CW). Do not infer correctness from motor spin alone. Attach scope/logic-analyzer traces for every direction.

### D. Disarm under load

1. Keep the Wi-Fi stress traffic running.
2. While the vehicle remains secured and propeller-free, issue Disarm using the authorized control path.
3. Verify the four PWM outputs return immediately to the **measured, T8.3-approved disarmed pulse**.
4. Verify no queued or stale actuator command restores an active pulse after Disarm.
5. Record the timestamps for the Disarm command, Commander state change and all four measured PWM transitions.

## 6. Pass criteria

| Criterion | Required result | Evidence |
|---|---|---|
| Rate-control maximum jitter under Wi-Fi stress | **< 1500 us** | Runtime snapshots + raw serial log |
| Combined rate-loop overruns | **0** | Runtime snapshot counters |
| Monotonic-clock errors | **0** | Runtime snapshot counter |
| Six-axis PWM sign matrix | All four channels match all six rows | Torque/actuator logs + scope traces |
| Disarm output | All four outputs reach approved disarmed pulse immediately; no stale reactivation | Scope trace + Commander/serial timestamps |
| Dual-client control ownership | Second client cannot take over the active owner | Authenticated client logs |
| I²C behavior | No unexplained sensor error growth or bus reset during stress | Before/after driver counters + sensor logs |
| Resource behavior | No watchdog reset; stack margins remain above the T8.5 minimum; per-core load is recorded | Supervisor logs |

A run is **FAIL** if any explicit timing, PWM-sign, disarm, ownership or watchdog criterion fails. Missing logs, unverified task affinity, unapproved ESC calibration, or missing prerequisites mean **BLOCKED**, not PASS.

## 7. Result record

| Field | Value |
|---|---|
| Date/time, operator | pending |
| Firmware commit / PR | pending |
| Board revision and physical module marking | pending |
| ESP-IDF version / sdkconfig hash | pending |
| IMU and ESC models/revisions | pending |
| ESC frequency and measured pulse calibration (from T8.3) | pending |
| Power/BEC/USB arrangement | pending |
| Task topology, affinities and priorities | pending |
| Wi-Fi offered/received pps, payload size, bytes and loss | pending |
| Timing sample count / nominal period | pending |
| Maximum jitter / maximum execution time | pending |
| Period / execution / combined overruns | pending |
| Clock errors | pending |
| Core 0 / Core 1 busy percentage | pending |
| WorkQueue stack high-water marks | pending |
| I²C error counters before/after | pending |
| Six-axis PWM traces | pending |
| Disarm PWM traces and latency | pending |
| Dual-client ownership logs | pending |
| Final result (PASS / FAIL / BLOCKED) | **BLOCKED — physical HIL not run** |

Attach raw serial logs, scope/logic-analyzer captures, the test-client traffic log and the exact firmware build artifact. Do not change calibration or mixer signs during the acceptance run without recording a new firmware revision and repeating the full affected test.
