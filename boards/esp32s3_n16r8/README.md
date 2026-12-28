# ESP32-S3 board profile (legacy component path: `esp32s3_n16r8`)

## Responsibility

This header-only component owns compile-time hardware assignments for the Shahbaz ESP32-S3 target. Its historical directory/component identifier is retained because the root project and existing component dependencies refer to it; the identifier does not prove which memory variant is fitted. Driver behavior belongs in `src/drivers/` and platform-specific implementation belongs in `platform/esp32s3/`.

## Board variant reported by the user

The [development board listing](https://thecaferobot.com/store/esp32-s3-wroom-1-development-board) identifies its module as ESP32-S3-WROOM-1-N8R2. The [Espressif module datasheet](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf) specifies 8 MB Quad-SPI flash and 2 MB Quad-SPI PSRAM for N8R2. The physical module marking has not yet been checked. The `sdkconfig.defaults` in this legacy directory now provisionally targets the listed N8R2 memory profile; do not flash until the physical marking is confirmed. The component/directory name remains `esp32s3_n16r8` only for compatibility with current CMake dependencies. The GPIO assignments below are project wiring choices, not pin connections verified from the product listing.

## Mapping

- ESC1–4: GPIO4–GPIO7 in motor order M1 front-left/CW, M2 front-right/CCW, M3 rear-left/CCW, M4 rear-right/CW.
- I²C SDA/SCL: GPIO8/GPIO9. Default addresses: MPU6050 `0x68`, MS5611 `0x77`, VL53L0X `0x29`, SHT30 `0x44`.
- Green LED GPIO10, red LED GPIO11, MPU6050 interrupt GPIO12, optional VL53L0X XSHUT GPIO13.
- MPU6050 installation contract: level, components facing up, positive X toward the vehicle front.

## Build and verification

`board_config.hpp` is a header-only ESP-IDF component and is also included by Host tests. Its compile-time assertions check unique GPIO assignments and the four-motor/I²C map. `CMakeLists.txt` exports the `include/` directory to components that require this board component. `sdkconfig.defaults` selects 8 MB QIO flash and Quad-mode, auto-detected PSRAM; the module's N8R2 variant supplies 2 MB PSRAM. PSRAM is initialized at boot and exposed through explicit heap-capability allocation rather than the general `malloc()` pool. CPU frequency and FreeRTOS tick rate are intentionally left at ESP-IDF defaults until task rates, CPU load, and timing margins are measured. Physical pin functions, module marking, address straps, PSRAM detection, and power remain subject to verification/HIL.

## Dependencies

The component has no dependency on flight modules. `main/` may depend on it; platform and flight code consume its constants through higher-level board integration.
