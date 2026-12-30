# ESP32-S3 platform backend

This directory contains initial ESP-IDF 5.4.4 implementations of selected contracts in `platform/include/shahbaz/platform`. These backends are not yet integrated into a flight-ready boot sequence.

| Contract | ESP-IDF implementation target | Board decision |
|---|---|---|
| HRT | `esp_timer_get_time()` | implemented in `platform/esp32s3/EspHrt.cpp`; public header remains SDK-independent; microseconds |
| RTOS | FreeRTOS pinned task, semaphore and task notifications | Core affinity must be measured after inventorying IDF tasks |
| I2C | `EspI2cBus` using `i2c_new_master_bus` and preallocated device handles | SDA 8, SCL 9, 100 kHz; physical pull-ups and address straps unverified |
| GPIO/ISR | `EspGpio` using GPIO driver and per-pin ISR service | restricted to 10/11/12/13; ISR callback must remain nonblocking |
| Storage | `EspNvsStorage` using namespace `shahbaz_params` | no automatic erase on init failure; arm state must be wired by the application |
| Wi-Fi | DtlsServer with WPA2 SoftAP, one UDP socket and up to two endpoint-bound Mbed TLS DTLS 1.2 sessions | DHE-PSK/AES-128-GCM/SHA-256, RFC 3526 group 14, HelloVerify cookie and anti-replay; no plaintext path |
| ESC PWM | pending confirmed ESC protocol and pulse range | no motor output backend or boot activation |

DtlsServer provides the first ESP-IDF Wi-Fi transport implementation. It validates provisioned credentials, starts a WPA2-only SoftAP with two-station capacity, accepts only UDP traffic mapped to an associated station IP/MAC, and gives each fixed IP/port endpoint an independent DTLS 1.2 state machine. Only successfully authenticated and decrypted datagrams are passed to WifiLink; there is no plaintext fallback. DHE uses the pinned RFC 3526 2048-bit MODP group 14. Handshake state, datagram queues, Mbed TLS callbacks and WifiLink calls are owned by one FreeRTOS task.

The transport is not started by app_main. A future composition root must supply a credential provider and non-blocking application callbacks before enabling it. This repository does not yet contain that provisioner or physical ESP32-S3/Android interoperability evidence. The official Android transport client is merged in `hrka6761/Shahbaz-Android-Controller` (merge commit `66016cce1eeaa0c23cfa3c001a41d915f9db0ce6`, client head `2310fb503a5d00b1c4fe227c4f66f62917e31d53`). CI run `52717129994` passed Kotlin compile/unit/lint/assemble and a Host cross-library DTLS 1.2 handshake plus encrypted application-data exchange against the pinned Espressif Mbed TLS server. This is not physical ESP32-S3/Android radio interoperability; that HIL remains pending. RSSI acquisition is best-effort through the ESP-IDF station-list API; failed/unavailable measurements remain invalid and must not be presented as zero. Build success is not hardware behavior or timing evidence. WorkQueue, RTOS task/core policy, watchdog supervision and actuator lifecycle remain unimplemented. Electrical checks (including safe BEC/USB separation and pull-up measurement) must precede power-on.
