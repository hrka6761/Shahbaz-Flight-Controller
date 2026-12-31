# T9.2 — 50 m Wi-Fi field-link verification (ground, propellers removed)

**Status:** software preparation complete for the analyzer, TIMESYNC and Android observer/manual-control client; Android latest-head CI is pending. The 50 m/two-phone physical field test has not been run. Never fill this record with simulated values or estimates.

## Safety and prerequisites

- Remove all propellers. Keep the flight controller disarmed and verify the PWM safe-output state.
- Do not run until the T8.3 output safety procedure and T8.4/T8.5 secure Wi-Fi/DTLS provisioning are accepted on the physical target.
- Confirm the SoftAP uses WPA2 and the application uses the same provisioned passphrase bytes for its DTLS-PSK identity/key arrangement. No plaintext UDP fallback and no second app password.
- Use two identified Android phones: A is the intended control owner; B is the observer/competing client.
- Record firmware SHA, Android application SHA, ESP-IDF version, board revision, phone model/Android version, antenna orientation, site/weather, measured route distance, and date/time.

## Clock synchronization and one-way delay evidence

The firmware now answers MAVLink 2 `TIMESYNC` requests only after a valid authenticated DTLS peer has been created. A request has `tc1=0` and the app's monotonic timestamp in `ts1`; the FC response mirrors `ts1`, places its receive-side monotonic timestamp in `tc1`, and targets the original MAVLink source system/component. TIMESYNC timestamps are nanoseconds. The controller converts its monotonic microsecond timestamp to nanoseconds. Responses are sent only to the requesting authenticated peer; responses (`tc1 != 0`) and requests addressed to another target are ignored.

Collect repeated TIMESYNC exchanges before and during the range test. The Android client must calculate and log its estimated `fc_minus_app_offset_us` and a conservative `clock_uncertainty_us` from the request/response round trips; do not assume the two monotonic clocks share an epoch. If clock calibration is absent, the analyzer will not count that probe as meeting the one-way latency target.

For each MANUAL_CONTROL frame, log its transmit time from Android's monotonic clock and the frame's extended per-peer MAVLink sequence. On the FC, log the matching accepted `ManualControlInput.seq` and `timestamp_sample` (FC monotonic microseconds) from the receive path. Use that extended sequence as `probe_id` in both CSV files. Include every sent probe in the TX file, including those that were lost or rejected. Preserve raw source logs.

## Analyzer CSV formats

All files are UTF-8 CSV with a header row. The analyser is `tools/hil/analyze_t9_2_link.py`; it uses only the Python standard library.

`app_tx.csv`:
```csv
phone_id,probe_id,app_tx_us,fc_minus_app_offset_us,clock_uncertainty_us
A,1001,123456789,4200,1800
```

`fc_rx.csv`:
```csv
phone_id,probe_id,fc_rx_us
A,1001,123461900
```

`commands.csv` records actual authorization attempts and outcomes. Include owner, observer, unauthenticated, and wrong-session attempts:
```csv
phone_id,command_id,authenticated,session_valid,owner_phone_id,accepted,command_name,trigger
A,1,true,true,A,true,MANUAL_CONTROL,USER
B,2,true,true,A,false,MANUAL_CONTROL,USER
B,3,false,false,A,false,MANUAL_CONTROL,UNAUTHENTICATED
B,4,true,false,A,false,MANUAL_CONTROL,WRONG_SESSION
```

`rssi.csv`:
```csv
phone_id,sample_us,rssi_dbm,valid
A,123450000,-67,true
```

`status.csv`:
```csv
sample_us,phone_id,connected,heartbeat_valid,green_led,red_led_mode,signal_quality,critical_warning_shown,sensor_id,sensor_valid,sensor_value_displayed_live
123450000,A,true,true,ON,OFF,WEAK,false,imu,true,true
```

The LED expectation follows the Wiring/Status LED contract: valid connected heartbeat = green ON/red OFF; otherwise green OFF/red `BLINK_500MS`. Record `red_led_mode=OFF` or `BLINK_500MS` exactly. Use `signal_quality=GOOD|WEAK|CRITICAL|UNKNOWN`; invalid sensor samples must have `sensor_value_displayed_live=false`.

## Exporting the Android TX evidence

The Android app stores the current session's raw TX evidence in its private app files directory as `t9_2_app_tx.csv`. While the app is connected, export the file from the test phone using:

```bash
adb shell run-as com.shahbaz.controller cat files/t9_2_app_tx.csv > app_tx.csv
```

Use the UI field "phone ID" as `A` for the owner phone and `B` for the observer/competing phone. Preserve a separate copy of each phone's CSV. The app records the extended MAVLink TX sequence, Android elapsed-realtime microseconds, and only a TIMESYNC offset/uncertainty sample no older than 3 seconds. Blank clock fields are intentional and must remain blank.

The FC-side `fc_rx.csv` must be captured independently from the accepted `ManualControlInput` topic/log: `phone_id`, the exact matching extended `probe_id`/sequence, and FC monotonic `timestamp_sample` in microseconds. Do not pair samples by row order or nearest timestamp; correlate only by the exact sequence ID. A TX row without a corresponding RX row is packet loss and remains in the all-sent denominator.

## Run the analyzer

```bash
python tools/hil/analyze_t9_2_link.py \
  --tx app_tx.csv --rx fc_rx.csv --commands commands.csv \
  --rssi rssi.csv --status status.csv \
  --distance-m 50 --los-verified \
  --owner-phone A --observer-phone B \
  --json-out t9_2_report.json --markdown-out t9_2_report.md
```

The one-way latency target is at most 50 ms for at least 95% of **all transmitted probes**. The analyzer uses the estimated one-way delay plus the recorded clock uncertainty as a conservative upper bound. Lost probes and probes without calibration remain in the denominator and cannot count as successes. The overall result is BLOCKED when essential evidence is entirely absent, FAIL when a measurable acceptance condition is violated, and PASS only when all checks have evidence and pass.

## Android software and control-rate evidence

The Android companion is implemented in [Draft PR #1](https://github.com/hrka6761/Shahbaz-Android-Controller/pull/1). The cross-library DTLS tests against Mbed TLS 3.6.4 passed on Android head `d5e2ffa6d82799a34dbf6fa210cf773c0a43969d` (CI runs `52931658560` and `52931652134`): valid PSK completed DTLS 1.2 and encrypted data exchange; wrong PSK and unknown device identity were rejected. The follow-up manual-control implementation is on a newer head; verify its current CI before accepting the control-rate code.

Manual control is owner-only and requires a separate explicit enable action after the authenticated control lease is accepted. The app sends only MAVLink MANUAL_CONTROL at 20 Hz while heartbeat and ownership remain fresh; it does not send ARM/takeoff/land from the slider panel. Disable sends one neutral-axis/mid-throttle packet to capture altitude, then stops sending. The Android TX probe ID is the extended MAVLink sequence (including Heartbeat/TIMESYNC packets), and `app_tx_us` uses Android elapsed-realtime microseconds. FC `ManualControlInput.seq` and `timestamp_sample` provide the matching receive evidence.

## Field procedure

1. On the ground with propellers removed, connect phone A, verify a fresh heartbeat, then explicitly claim control. Capture telemetry and TIMESYNC samples.
2. Keep A connected as owner. Connect phone B and attempt MANUAL_CONTROL and flight commands. B may observe, but zero B commands may be accepted. Repeat with invalid credentials and a wrong/stale DTLS session; they must not be accepted.
3. Walk a measured line-of-sight route to at least 50 m and back. Keep the aircraft disarmed. Record all transmit, receive, RSSI, heartbeat, signal-quality, LED, and sensor-validity samples.
4. Verify a CRITICAL signal warning appears before link loss and does not originate an automatic LAND command.
5. Disconnect or invalidate one sensor in a controlled ground test and verify the app marks it invalid/unavailable rather than showing its previous value as live.
6. Preserve the original CSV/log files, analyzer JSON/Markdown report, photographs of the measured route, and the exact tested firmware/app SHAs.

## Acceptance record

| Metric | Result | Acceptance |
|---|---|---|
| LoS distance | pending | at least 50 m |
| Total probes / received / lost | pending | all sent probes included |
| One-way delay upper bound <= 50 ms | pending | at least 95% of all sent probes |
| RSSI min / median / max | pending | measured values only; thresholds must come from board/radio calibration |
| Phone B accepted control commands | pending | 0 |
| Unauthenticated / wrong-session accepted commands | pending | 0 |
| CRITICAL warning shown / automatic LAND | pending | warning shown; 0 warning-triggered LAND commands |
| LED synchronized with connection/heartbeat | pending | all samples match Wiring contract |
| Invalid sensor value shown as live | pending | 0 |

**Current result: NOT RUN.** The firmware host tests and analyzer tests are software evidence only. The 50 m radio test, real two-phone arbitration, RSSI calibration, physical LED observation and one-way latency measurements remain hardware/field gates.
