# ESP32-S3 platform backend

This directory is reserved for the ESP-IDF implementations of the contracts in `platform/include/shahbaz/platform`. Pin the ESP-IDF version before adding concrete driver code: IDF 5.4 uses the new I2C master API, while other versions expose different lifecycle details.

| Contract | ESP-IDF implementation target | Board decision |
|---|---|---|
| HRT | `esp_timer_get_time()` | microseconds |
| RTOS | FreeRTOS pinned task, semaphore and task notifications | Core affinity must be measured after inventorying IDF tasks |
| I2C | `i2c_master` bus/device handles | SDA 8, SCL 9, start at 100 kHz |
| GPIO/ISR | GPIO driver, ISR only records/notifies | outputs 10/11, optional XSHUT 13, input 12 |
| Storage | NVS namespace `shahbaz_params` | writes rejected while armed |

No concrete backend is enabled yet. The IDF toolchain and board are not available in this checkout session; claiming HAL/HIL acceptance without them would be false. Electrical checks (including safe BEC/USB separation and pull-up measurement) must precede power-on.
