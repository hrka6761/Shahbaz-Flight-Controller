# T8.4 — SoftAP / UDP / DTLS 1.2 HIL verification record

## Status

**Pending physical validation.** Firmware DTLS backend, its `AppRuntime` composition/explicit start API, the per-peer application bridge, and Android client software are implemented. The server can be started only by calling `AppRuntime::start_wifi_transport()` with credentials supplied by a secure provisioner; `app_main` deliberately does not auto-start it. Firmware CI run `52765542747` passed Host ASan/UBSan, TSan and ESP-IDF v5.4.4 build. Do not mark this form Pass based on Host tests or ESP-IDF compilation.

## Test prerequisites

- ESP32-S3 board with the physical module marking and flash/PSRAM configuration independently verified.
- Firmware software candidate commit SHA `e447d2e6549370a0d67fbdda86b1f7a3c21ae3fd` (update to the exact flashed commit when HIL is performed), ESP-IDF version (must be v5.4.4), board revision and antenna configuration recorded.
- Android client commit SHA and version recorded. The client must use the same DTLS 1.2 suite, DH group and PSK identity contract.
- Provision a cryptographically random 32–63 character visible-ASCII passphrase through the approved provisioning path. The exact passphrase must not be committed, logged or copied into test reports. The same bytes must configure WPA2 and DTLS PSK.
- Test on a bench with propellers removed and motor power physically disconnected. No flight/arm test is part of T8.4.
- Instrument both clients and ESP32 with synchronized monotonic timestamps, or record the synchronization method and uncertainty. Do not infer one-way latency from RTT/2 unless symmetry is separately justified.

## Host cross-library DTLS loopback prerequisite

The Android CI completed a real localhost handshake between the Bouncy Castle client and `ssl_server2` built from Espressif Mbed TLS commit `ffb280bb63c78bfec1e1ab55040671768c85c923`, the same Mbed TLS source revision pinned by ESP-IDF v5.4.4. The client also exchanged encrypted application data and verified the negotiated DTLS version and cipher suite.

| ID | Scenario | Procedure | Expected result | Result |
|---|---|---|---|---|
| H-01 | DTLS 1.2 host loopback | Launch the pinned Mbed TLS UDP server on localhost with RFC 3526 group 14, cookie exchange and the approved PSK identity; connect using the Android Bouncy Castle client. Exchange one application datagram. | Handshake completes with exactly `TLS_DHE_PSK_WITH_AES_128_GCM_SHA256`, DTLS 1.2 and group 14; encrypted application data is received. This verifies cross-library host protocol compatibility only, not ESP32-S3 runtime or Android radio behavior. | **PASS** — Android CI run `52717129994`, client commit `2310fb503a5d00b1c4fe227c4f66f62917e31d53` |

## Functional and security matrix

| ID | Scenario | Procedure | Expected result | Result |
|---|---|---|---|---|
| F-01 | SoftAP configuration | Start the provisioned server and inspect AP configuration from two test phones. | WPA2-PSK only, configured SSID, at most two associated stations; no open/WEP fallback. | pending |
| F-02 | Valid DTLS client | Connect Android client and complete handshake. Record negotiated protocol and suite. | DTLS 1.2 and TLS_DHE_PSK_WITH_AES_128_GCM_SHA256; peer becomes authenticated only after full handshake. | pending |
| F-03 | Wrong PSK | Attempt handshake using an incorrect passphrase. | Handshake fails; no session token, no MAVLink reaches WifiLink, no plaintext downgrade. | pending |
| F-04 | Plaintext UDP | Send ordinary MAVLink bytes to the UDP port without DTLS protection. | No MAVLink command accepted and no link marked authenticated. | pending |
| F-05 | HelloVerify / cookie | Send an initial ClientHello, then complete the cookie exchange; repeat with an invalid cookie. | HelloVerify is returned before allocating an authenticated peer; invalid cookie does not create a session. | pending |
| F-06 | Tamper / replay | Capture a valid DTLS application record; send a modified copy and then replay the original record. | Modified record fails authentication; duplicate record is rejected by DTLS anti-replay. | pending |
| F-07 | Endpoint binding | After handshake, send packets from a different UDP source port or IP while retaining the same station association. | Packet is not routed into the existing peer state; endpoint rebinding requires a fresh session. | pending |
| F-08 | Two clients | Connect two phones concurrently. Send heartbeats from both and attempt control claim from each. | Two independent authenticated sessions; only explicit owner may control; competing commands receive the core's rejected ACK. | pending |
| F-09 | Disconnect / reconnect | Abruptly disable Wi-Fi on owner, reconnect, then repeat with the observer. | Old session closes and lease is released; new session has fresh identity/state and must claim control again. | pending |
| F-10 | RSSI association | Compare per-peer RSSI reported by firmware with a calibrated independent measurement at fixed positions. | RSSI is assigned to the correct station; unavailable measurement is reported invalid/unknown, never fabricated as 0 dBm. | pending |
| F-11 | Handshake/read timeout | Stop handshake mid-flight and separately stop application traffic after authentication. | Incomplete handshake is freed within configured deadline; idle authenticated peer is closed by the application timeout. | pending |
| F-12 | Queue pressure | Sustain ingress above the configured service rate and record queue saturation. | Bounded memory; overload drops are counted/visible; no heap growth or cross-peer data leakage. | pending |
| F-13 | Link status and LED response | With both peers connected, stop the control owner's heartbeat and separately disconnect Wi-Fi; then restore heartbeat/reconnect. | `LinkStatus` becomes invalid within the task's timeout; green LED is off and red LED blinks per the approved lights contract; recovery requires a fresh valid heartbeat/claim. RSSI Critical alone must not trigger Landing. | pending |

## Performance baseline

Send **1,000 timestamped application datagrams at 50 Hz** per test run. Repeat with one and two authenticated clients. Report raw CSV/logs and exact firmware/client commits.

| Metric | One client | Two clients | Acceptance / notes |
|---|---:|---:|---|
| Packets sent / received / lost | pending | pending | Report absolute loss and percentage. |
| One-way latency p50 / p95 / p99 | pending | pending | Include clock synchronization method and uncertainty; 50 m / 50 ms field threshold belongs to T9.2. |
| Jitter (definition + p50/p95/p99) | pending | pending | State calculation method. |
| ESP32 CPU load per core | pending | pending | Include measurement window and sampling method. |
| Minimum free heap / stack high-water mark | pending | pending | Include memory pressure during two-peer handshake. |
| RSSI per station | pending | pending | Report dBm and independent reference method. |
| DTLS retransmissions / handshake duration | pending | pending | Capture successful and failed handshake behavior. |
| RX/TX queue drops | pending | pending | Must be attributable to the correct peer. |
| Disconnect-to-LinkStatus-invalid time | pending | pending | Include owner lease release and LED status path. |

## Evidence to attach

- ESP-IDF build log and firmware artifact SHA-256.
- Serial log with secret values redacted.
- Android client test log and packet capture with payload/key material removed.
- Raw latency/jitter/CPU/RSSI CSV plus analysis script.
- Photographs of the bench setup with propellers removed and motor power isolated.
- Record all deviations and failed test runs; do not retain only the best run.

## Current blockers

- Android transport client has been merged into the official repository (`hrka6761/Shahbaz-Android-Controller`, merge commit `66016cce1eeaa0c23cfa3c001a41d915f9db0ce6`). CI run `52717129994` passed Kotlin compile/unit/lint/assemble and cross-library Host loopback against pinned Espressif Mbed TLS; physical Android↔ESP32-S3 interoperability is not yet demonstrated.
- Firmware backend head `f70342ba00969d691486c1898d6e7b6e8c3487e9` is under final ESP-IDF/Host CI run `52730676820`; no physical ESP32-S3 + Android HIL run has been executed in this environment.
- Credential provisioning and final system composition-root/LED integration remain separate integration work.
