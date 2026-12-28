# ESP32-S3 platform backend

This directory contains initial ESP-IDF 5.4.4 implementations of selected contracts in `platform/include/shahbaz/platform`. These backends are not yet integrated into a flight-ready boot sequence.

| Contract | ESP-IDF implementation target | Board decision |
|---|---|---|
| HRT | `esp_timer_get_time()` | implemented in `platform/esp32s3/EspHrt.cpp`; public header remains SDK-independent; microseconds |
| RTOS | FreeRTOS pinned task, semaphore and task notifications | Core affinity must be measured after inventorying IDF tasks |
| I2C | `EspI2cBus` using `i2c_new_master_bus` and preallocated device handles | SDA 8, SCL 9, 100 kHz; physical pull-ups and address straps unverified |
| GPIO/ISR | `EspGpio` using GPIO driver and per-pin ISR service | restricted to 10/11/12/13; ISR callback must remain nonblocking |
| Storage | `EspNvsStorage` using namespace `shahbaz_params` | no automatic erase on init failure; arm state must be wired by the application |
| ESC PWM | pending confirmed ESC protocol and pulse range | no motor output backend or boot activation |

WorkQueue, task/core policy, watchdog supervision, Wi-Fi transport and actuator lifecycle remain unimplemented. Compile success does not establish hardware behavior or timing. Electrical checks (including safe BEC/USB separation and pull-up measurement) must precede power-on.
