# Shared Drivers

`I2CDevice` wraps a 7-bit-address platform bus with register read/write helpers and counts failed transactions. `AccelHelper` and `GyroHelper` apply caller-supplied SI scale factors and attach sample timestamps; scale calibration and axis rotation belong to the sensor-calibration layer. `LedController` drives GPIO10 green solid for a valid link and GPIO11 red at a 1 Hz cycle (500 ms on/off) for an invalid link request.

Unit tests use fake I2C and GPIO backends. Hardware sign and scale checks still require the installed sensors and board.
