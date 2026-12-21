# T8.4 — SoftAP/UDP transport verification record

## Prerequisites

- Pin ESP-IDF version and record board/firmware commit.
- Obtain the approved application protocol and `wifi_link` authentication/key-exchange implementation. Do not send control commands over an open or unauthenticated network.
- Use a bench setup with propellers removed.

## Test run

Send 1,000 timestamped packets at 50 Hz. Include authorized connection, wrong credential, replay/duplicate sequence, second-client takeover attempt, abrupt disconnect, and reconnect. Record RSSI, packet loss, p50/p95/p99 one-way latency, jitter, CPU load by core, and LED/LinkStatus transitions. State how clocks are synchronized or how one-way delay is inferred.

| Metric | Result | Acceptance |
|---|---:|---|
| Authenticated client accepted | pending | yes |
| unauthenticated / wrong-session command accepted | pending | 0 |
| second client command accepted | pending | 0 |
| packets / lost | pending | report |
| p50/p95/p99 one-way latency | pending | report; 50 m threshold belongs to T9.2 |
| RSSI and CPU/jitter | pending | report |
| disconnect/reconnect LinkStatus and LEDs | pending | expected transition |

No acceptance result can be recorded until protocol and hardware are available.
