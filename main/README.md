# Firmware boot integration (T8.5)

The ordered boot contract is:

1. Initialize NVS, HRT, GPIO, I2C and PWM with actuator outputs held disarmed.
2. Initialize uORB and load parameters.
3. Start WorkQueues only after the ESP-IDF internal task/core inventory and timing measurements are recorded.
4. Start sensor drivers, sensor validation, EKF, land detector, control modules, allocator, manual control, Commander, Wi-Fi link and LEDs.
5. Publish valid status only after each module reports ready; on any startup failure keep actuator outputs disarmed and expose the failing stage.

This is the integration contract, not an implemented `app_main`. Do not report dual-core stability, memory/CPU headroom, stack margins or post-boot allocation behavior until measured on the board.
