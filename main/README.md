# Main application entry

## Responsibility

`app_main.cpp` is the ESP-IDF application entry point. In T0.3 it intentionally remains empty apart from compile-time board integration; complete module startup and task wiring belong to T8.5.

## Build and verification

The ESP-IDF root project registers the board component from `boards/esp32s3_n16r8/`. `main` depends on the board constants and does not own sensor, control or communication logic. Build with the project's pinned ESP-IDF environment; no flashing is required for T0.3.

## Dependencies

`main` may depend on board configuration and platform/module startup code. It must not duplicate GPIO assignments or implement driver behavior.
