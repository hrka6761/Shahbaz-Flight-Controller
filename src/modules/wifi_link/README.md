# Wi-Fi Link Protocol v1

This module implements the authenticated UDP control protocol for the flight
controller. It is intentionally separate from the Android project's existing
USB serial Protocol v2; the two transports do not share framing.

## Credentials and mutual authentication

The app reuses the exact WPA2 SoftAP passphrase supplied when joining Wi-Fi.
It does not ask for a second password. Both sides derive a 32-byte pairing key:

- KDF: PBKDF2-HMAC-SHA-256, 100,000 iterations.
- Salt: the 15 ASCII bytes `SHAHBAZ-WIFI-V1` followed by the device's six-byte ID.
- Password input: raw UTF-8 bytes, 8..63 bytes.

The server sends a fixed 46-byte challenge frame:

| Offset | Size | Meaning |
|---:|---:|---|
| 0 | 2 | ASCII `SH` |
| 2 | 1 | Protocol version = 1 |
| 3 | 1 | Handshake type = 1 (challenge) |
| 4 | 6 | Device ID |
| 10 | 16 | Random boot nonce |
| 26 | 16 | Random server nonce |
| 42 | 4 | Random session ID, big-endian |

The app responds with a fixed 56-byte frame: the same 4-byte prefix with
handshake type 2, then client ID (4 bytes, big-endian), client nonce (16 bytes),
and client proof (32 bytes). The client proof is HMAC-SHA-256 over the canonical
transcript defined in `SessionHandshake::build_transcript`.

The server derives a session key with HKDF-SHA-256:
- IKM: pairing key.
- Salt: boot nonce || server nonce || client nonce.
- Info: `SHAHBAZ-SESSION1` || device ID || client ID (BE) || session ID (BE).
- Output: 32 bytes.

The server returns a 40-byte proof frame (prefix/type 3, session ID, 32-byte
server proof). The app must verify this proof before sending control traffic.
The challenge, response and proof layouts are implemented by `HandshakeCodec`.

## Authenticated UDP data frame

Every data datagram is:

| Offset | Size | Meaning |
|---:|---:|---|
| 0 | 2 | ASCII `SH` |
| 2 | 1 | Version = 1 |
| 3 | 1 | Packet type |
| 4 | 4 | Client ID, big-endian |
| 8 | 4 | Session ID, big-endian |
| 12 | 4 | Sequence, big-endian |
| 16 | 2 | Payload length, big-endian |
| 18 | 0..256 | Payload |
| after payload | 2 | CRC-16/CCITT-FALSE over header + payload |
| end | 16 | First 16 bytes of HMAC-SHA-256 over header + payload + CRC |

A two-byte CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`, xorout `0`) follows the payload. The 16-byte HMAC-SHA-256 truncation covers header, payload and CRC. Maximum datagram size is 292 bytes. The sequence gate uses unsigned
half-range comparison, so normal 32-bit wrap-around is supported. A duplicate,
old, malformed, tampered, wrong-client or wrong-session packet is rejected
before any command is published.

Packet types:

| Value | Name | Payload |
|---:|---|---|
| 1 | Heartbeat | Empty |
| 2 | ManualControl | 8-byte control payload |
| 3 | VehicleCommand | 29-byte command payload |
| 4 | Telemetry | 45-byte telemetry payload |
| 5 | StartControl | Empty; claims control ownership |
| 6 | StopControl | Empty; releases control ownership |

A `SessionManager` is shared across all peer endpoints. Each connected phone
has its own `WifiLinkHandshakeServer`, `HmacAuthenticator`,
`ProtocolCodec`, `HeartbeatMonitor`, and peer-bound `WifiTransport`.
Authentication alone does not grant control. A peer must first send an authenticated `Heartbeat`; application
authentication alone does not assert `LinkStatus.connected`. The first
authenticated phone sending `StartControl` with a fresh heartbeat becomes the
sole control owner. Other authenticated phones may continue sending heartbeat
packets, but those packets do not overwrite the current owner's LinkStatus and
their start/manual/command packets are rejected while the owner holds control.
`StopControl` releases only control ownership (the authenticated Wi-Fi link
remains connected); peer disconnect or heartbeat timeout releases ownership
and invalidates that peer's session. Manual-control and vehicle commands are
accepted only from the current owner while its heartbeat is fresh.

## Heartbeat and RSSI

The default authenticated-heartbeat timeout is **3,000,000 microseconds (3 seconds)**.
At exactly 3 seconds the heartbeat is still fresh; after that boundary it
expires, control ownership is released, the peer session key is cleared and
LinkStatus reports the link as disconnected. This threshold aligns with the
Commander communication-loss transition. RSSI thresholds default to GOOD at
-60 dBm and WEAK at -75 dBm, but are configurable; these defaults are starting
values only and require field logging to validate. CRITICAL RSSI is a warning
classification only and never creates a LAND command.

## Fresh telemetry snapshot construction

`TelemetrySnapshotBuilder` reads only the current message samples and checks
each sample's FC-monotonic `timestamp_sample` against a configurable maximum
age before setting its validity bit. Defaults are 250 ms for barometer altitude,
100 ms for IMU, 250 ms for VL53L0X range, 2 s for SHT30 and 3 s for the
authenticated link. Missing, stale, invalid, out-of-range or non-finite data
is emitted as zero with the corresponding validity flag clear; the builder is
stateless and never reuses a previous sample. RSSI `CRITICAL` remains a valid
link warning state when the authenticated heartbeat itself is fresh.

## Payloads

- **ManualControl (8 bytes):** roll, pitch and yaw as signed Q15 big-endian
  values; throttle as unsigned 0..65535. The flight controller timestamps the
  setpoint on receipt; phone wall-clock timestamps are not trusted.
- **VehicleCommand (29 bytes):** one command ID (Arm=1, Disarm=2, Takeoff=3,
  Land=4, TakeoverControl=5), followed by seven IEEE-754 binary32 parameters,
  each big-endian.
- **Telemetry (45 bytes):** `TL`, version, 16-bit validity flags, monotonic
  timestamp, altitude (mm), flight duration (s), RSSI, signal quality,
  accelerometer and gyro vectors, barometer altitude, range, temperature and
  humidity. Invalid fields are encoded as zero with their validity bit clear.
  Out-of-range and non-finite valid values are rejected.

Validity bits 0..7 represent altitude, flight duration, link, accelerometer,
gyroscope, barometer, range and SHT30 respectively.

## Platform and safety notes

- `EspRandomSource` uses ESP-IDF `esp_fill_random`; challenge creation must
  occur after the Wi-Fi radio is enabled so the hardware entropy source is
  active.
- `WifiTransport` is peer-bound. The SoftAP/UDP adapter must create one
  transport/endpoint per remote station while sharing the same
  `SessionManager`.
- Host tests use deterministic randomness and `MockWifiTransport`; they cover
  standard HMAC/PBKDF2/HKDF vectors, mutual authentication, replay/tamper
  rejection, two-client control arbitration, heartbeat expiry and telemetry
  validity/range handling.
- The Android companion implementation must use the exact byte layouts and
  KDF/transcript above. Cross-platform golden-vector tests and a real SoftAP
  interoperability test are still required before deployment.
- PBKDF2 latency on the ESP32-S3, WPA2 configuration, packet-loss behaviour,
  actual UDP socket integration and HIL/flight behaviour have not been measured
  by Host tests. No real-flight safety claim is made.
