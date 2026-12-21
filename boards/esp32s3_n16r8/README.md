# ESP32-S3 N16R8 board

## Responsibility

This component owns compile-time hardware assignments for the ESP32-S3-WROOM-1 N16R8 target. It exposes constants only; driver behavior belongs in `src/drivers/` and platform-specific implementation belongs in `platform/esp32s3/`.

## Mapping

- ESC1–4: GPIO4–GPIO7 in motor order M1 front-left/CW, M2 front-right/CCW, M3 rear-left/CCW, M4 rear-right/CW.
- I²C SDA/SCL: GPIO8/GPIO9. Default addresses: MPU6050 `0x68`, MS5611 `0x77`, VL53L0X `0x29`, SHT30 `0x44`.
- Green LED GPIO10, red LED GPIO11, MPU6050 interrupt GPIO12, optional VL53L0X XSHUT GPIO13.
- MPU6050 installation contract: level, components facing up, positive X toward the vehicle front.

## Build and verification

`board_config.hpp` is a header-only ESP-IDF component and is also included by Host tests. Compile-time assertions check unique GPIO assignments and the four-motor/I²C map. `sdkconfig.defaults` selects 16 MB flash, octal PSRAM auto-detection and 240 MHz CPU; FreeRTOS tick rate remains the ESP-IDF default pending timing analysis. Physical pin functions, module address straps, PSRAM size and power remain subject to HIL confirmation.

## Dependencies

The component has no dependency on flight modules. `main/` may depend on it; platform and flight code consume its constants through higher-level board integration.
