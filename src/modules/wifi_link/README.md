# Wi-Fi Link Core

The Wi-Fi application layer uses MAVLink 2 with the upstream common dialect. WifiLink.hpp owns only fixed-memory application policy; it does not implement a UDP packet format, key exchange, authentication tags, encryption, or a replay window.

## Trust boundary

The platform transport (T8.4) must complete DTLS 1.2 authentication and decryption before calling WifiLink::receive. The API accepts a `DtlsPeerSession` handle rather than a caller-supplied authentication boolean. Only the platform ESP32-S3 `DtlsServer` may construct a production handle after a successful handshake. The handle is move-only (not copyable), so one transport owner controls its lifetime; the opaque non-zero ID is unique for the lifetime of that session. Host tests use an explicit mock factory. Every peer has independent parser, sequence and heartbeat state. The first valid GCS HEARTBEAT also pins the MAVLink system/component IDs for that DTLS session.

transport_closed must be called when the DTLS session closes. tick must be called periodically with the Flight Controller's monotonic microsecond clock. DTLS remains responsible for confidentiality, peer authentication and datagram replay protection.

## Application policy

- At most two authenticated peers are retained concurrently. Both may observe while connected, but only one may own control.
- A peer becomes connected only after a fresh HEARTBEAT from a MAVLink GCS (MAV_TYPE_GCS plus MAV_AUTOPILOT_INVALID).
- Each DTLS peer is bound to the system/component IDs in its first valid GCS HEARTBEAT; later frames with a different MAVLink source identity are dropped. The first peer with a fresh heartbeat to issue COMMAND_LONG / MAV_CMD_USER_1 with param1 = 1 claims control. Parameters 2–7 must be zero or NaN. A competing peer receives COMMAND_ACK / MAV_RESULT_TEMPORARILY_REJECTED.
- Only the owner may issue MANUAL_CONTROL or flight commands. Manual input is mapped using MAVLink axes (x pitch, y roll, r yaw) and Shahbaz's normalized [0,1] multicopter throttle.
- COMMAND_LONG requests are mapped to VehicleCommand and acknowledged with the standard MAVLink COMMAND_ACK. Unsupported commands receive MAV_RESULT_UNSUPPORTED; parameter errors receive MAV_RESULT_DENIED; a missing heartbeat or occupied control lease receives MAV_RESULT_TEMPORARILY_REJECTED.
- Owner transport close or heartbeat expiry releases the lease and sets awaiting_takeover. A new fresh heartbeat plus a new explicit claim is required before control resumes.
- RSSI thresholds have no radio-specific defaults. Until configured from measured board data, RSSI classification is Unknown. CRITICAL is informational and does not request landing.

## Telemetry mapping

- HEARTBEAT reports QUADROTOR, armed state and Commander failsafe state.
- HIGHRES_IMU maps body-FRD acceleration (m/s²) and angular rate (rad/s); invalid sensor groups are NaN and are not marked in fields_updated.
- SCALED_PRESSURE converts Pa to hPa and Celsius to centi-degrees Celsius. Unavailable differential pressure is NaN.
- ALTITUDE maps barometric relative altitude to altitude_relative (positive up); unsupported altitude references and bottom clearance remain NaN.
- DISTANCE_SENSOR converts metres to centimetres, uses the downward-facing laser orientation and only publishes range_status == 0 samples.
- HYGROMETER_SENSOR uses the MAVLink centi-degree Celsius and centi-percent units.
- WIFI_RSSI is reported with NAMED_VALUE_FLOAT as signed dBm only while the link has a valid measured RSSI. RSSI quality never commands a landing.

Freshness is checked against the Flight Controller's monotonic clock before every sensor/status message is encoded. The transport must timestamp an RSSI value only when a real measurement is supplied; heartbeat refresh must not refresh RSSI age. The default limits are configurable in `TelemetryFreshnessConfig`: 10 ms for the 1 kHz MPU6050 stream, 20 ms for the MS5611 OSR1024 conversion loop (~5 ms D2+D1), 100 ms for the VL53L0X driver's 33 ms period, 250 ms for the SHT30 driver's 100 ms period plus its 15 ms conversion, and 250 ms for measured RSSI/link snapshots. Future-dated and stale samples are omitted. The app must still apply its own receive-side stream timeout.

Flight time is sent as `NAMED_VALUE_INT/FLIGHT_MS`. Signal quality is sent as `NAMED_VALUE_INT/WIFI_QUAL` (1=Good, 2=Weak, 3=Critical); `NAMED_VALUE_FLOAT/WIFI_RSSI` carries dBm. Unknown or stale link quality is omitted.

## Integration boundary

WifiLinkCallbacks connect accepted ManualControlInput and VehicleCommand events to the firmware topic publisher and send generated MAVLink COMMAND_ACK messages back through the same authenticated peer transport. Shared sensor telemetry uses broadcast_telemetry(); per-station values such as WIFI_RSSI use send_telemetry_to_peer() so one station's RSSI is never broadcast to another station. The receive path caps authenticated UDP datagrams at four MAVLink-maximum frames and rejects outgoing messages that are not MAVLink 2 from the configured Flight Controller system/component. All public methods must be serialized on one transport executor; callbacks execute synchronously and must not block or re-enter the core.

The ESP-IDF platform component now contains DtlsServer, which starts WPA2 SoftAP and an endpoint-bound UDP/DTLS 1.2 server when an application explicitly supplies provisioned credentials and calls start(). The server uses the approved DHE-PSK/AES-128-GCM/SHA-256 suite, RFC 3526 group 14, HelloVerify cookies, DTLS anti-replay and fixed-size per-peer queues. It passes plaintext to WifiLink only after authentication and binds each peer to its station IP/MAC and UDP source port. A single FreeRTOS task serializes all WifiLink and Mbed TLS state operations.

The backend is composed into `AppRuntime` but deliberately not started from `app_main`: no approved secure credential-provisioning adapter is available yet. An application that has obtained `WifiCredentialsView` from that provisioner may explicitly call `AppRuntime::start_wifi_transport()`. `WifiTelemetryWorkItem` publishes fresh shared sensor/status telemetry through the bounded DTLS TX queue; `WifiLinkTopicBridge` forwards authenticated control/command callbacks to uORB, publishes global link health only for the current controller owner, and sends RSSI/quality only to the matching peer. Observer disconnect cannot clear the owner's link state, and only telemetry frames rejected by the peer queue are retried.

The official Android repository was empty when T9.2 work started and is being rebuilt in [Draft PR #1](https://github.com/hrka6761/Shahbaz-Android-Controller/pull/1). The Android client now has selected-Wi-Fi binding, DTLS 1.2 PSK pinned to DHE-PSK/AES-128-GCM/SHA-256 and RFC 3526 group 14, MAVLink 2 framing/CRC, Heartbeat/TIMESYNC, validity-aware telemetry, and an owner-only manual-control UI. Interoperability tests against Mbed TLS 3.6.4 have passed: valid PSK performs a DTLS 1.2 handshake and encrypted data exchange; wrong PSK and unknown identity are rejected. This is Host loopback evidence, not physical ESP32-S3 radio acceptance. Manual control is sent only after explicit user enable and only while the peer retains the control lease and fresh heartbeat; the current latest Android commit CI is pending.

## Time synchronization for measured link latency

Authenticated peers may send MAVLink 2 TIMESYNC requests before claiming control. The request must have `tc1 == 0`, a positive `ts1`, and a target system/component of either zero or the configured Flight Controller identity. The FC responds through the same authenticated peer only, mirrors `ts1`, targets the requesting MAVLink source IDs, and reports the receive-side monotonic time in `tc1`. MAVLink defines these timestamps in nanoseconds; the FC monotonic source is microseconds and is converted with overflow checking. Responses and requests for other targets are ignored. This supports app/FC clock-offset estimation; it does not itself prove 50 ms field latency. See the [MAVLink TIMESYNC protocol](https://mavlink.io/en/services/timesync.html).

The accepted MANUAL_CONTROL topic carries the per-peer extended MAVLink sequence and the FC receive timestamp. The HIL logger must correlate the app's outbound extended sequence with that accepted topic sample. The Python T9.2 evidence analyzer requires the clock offset and uncertainty to be present for each latency calculation; it counts every sent probe, including losses, in the 95% denominator.

## Verification

shahbaz_wifi_link_core_test covers invalid DTLS-session handles, heartbeat requirement, explicit owner claim, second-peer denial, control filtering, command acknowledgement, heartbeat expiry, transport close, fixed peer capacity and uncalibrated RSSI behavior. These Host tests do not prove DTLS operation or physical Wi-Fi behavior.


Each newly granted control lease increments the monotonic `LinkStatus.control_lease_generation` (zero is reserved for uninitialized/legacy state). Repeated claims by the current owner do not increment it. Consumers use this generation to reset per-session command replay windows even if a reconnect reuses the same client ID or a transient `awaiting_takeover` snapshot is coalesced.

## Android manual-control rate and ownership

The rebuilt Android client exposes roll, pitch, yaw and throttle sliders only while the authenticated DTLS peer is the current control owner. The manual sender is disabled by default and requires a separate explicit user action after the control-claim COMMAND_ACK is accepted and addressed to GCS system 255/component 190. It sends MAVLink `MANUAL_CONTROL` at 20 Hz (50 ms nominal interval) and never sends ARM, takeoff or land from that control panel.

Axis mapping matches `MavlinkMessageMapper::manual_control`: MAVLink x=pitch in [-1000,1000], y=roll in [-1000,1000], r=yaw in [-1000,1000], z=throttle in [0,1000]. The app extends its outbound 8-bit packet sequence across Heartbeat/TIMESYNC/control packets so app TX records can be correlated with `ManualControlInput.seq` on the FC. The UI snapshot callback is rate-limited separately from the 20 Hz manual sender.

On user disable, the app sends one neutral-axis / mid-throttle setpoint while ownership is still fresh, then stops transmitting. The firmware FlightModeManager maps neutral throttle 0.5 to current-altitude hold; after the manual input freshness timeout, stale stick data is not replayed and the controller remains in the documented altitude-hold/failsafe path. If ownership or heartbeat is lost, manual transmission stops immediately without sending stale or cached input.

The app exposes the extended probe ID and Android monotonic TX timestamp for the T9.2 logger. The FC-side `ManualControlInput.timestamp_sample` is the matching receive timestamp; both CSV rows must use the exact same extended sequence as `probe_id`. The 95%/50 ms field target remains unmeasured until the propeller-free two-phone range test is run.

## TX CSV evidence export

The Android companion stores raw manual-control transmit evidence in its private app files directory as `t9_2_app_tx.csv`. Export it from the connected test phone with `adb shell run-as com.shahbaz.controller cat files/t9_2_app_tx.csv > app_tx.csv`. The Android client records the extended MAVLink sequence as `probe_id`, Android monotonic TX time in microseconds, and only a TIMESYNC calibration no older than 3 seconds. The FC receive logger must independently record the exact same `ManualControlInput.seq` and FC `timestamp_sample`; pair rows only by sequence, never by row order or nearest time. The analyzer's all-sent denominator includes every TX row.
