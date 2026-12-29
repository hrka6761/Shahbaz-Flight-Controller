# Shared Driver Foundations

## I2CDevice

`I2CDevice` is a fixed-address, allocation-free wrapper around `platform::I2cBus`. It accepts a typed `DeviceId` containing the bus type, unshifted 7-bit address and device type, while retaining an address-only compatibility constructor. Register access includes `write_command`, `write_reg`, `read_reg` and bounded-timeout `read_regs`. Failed bus transactions increment a saturating `error_count`; invalid arguments rejected before bus access do not.

## Sensor helpers

`AccelHelper` and `GyroHelper` convert signed raw 16-bit samples to caller-calibrated SI units (m/s² and rad/s). They store separate publication and sample timestamps. A raw axis at `INT16_MIN` or `INT16_MAX` is retained in the output but sets the message's `clipping` flag, allowing downstream validation to reject or down-weight saturated data. Null input or a non-finite/non-positive scale returns false and resets the output message to its safe invalid defaults.

Axis rotation, bias calibration and sensor-specific scale selection belong to the sensor-calibration and device-driver layers, not these generic helpers.

## LED policy

`LedController` drives GPIO10 green solid when a valid `LedControl` requests it and GPIO11 red with a 500 ms on/off phase when a valid request indicates a lost link. A red warning takes priority if both green and red are requested together; invalid control messages force both outputs off. The update method accepts a monotonic timestamp, so Host tests can drive it deterministically with `FakeClock`.

## Verification

Host tests use fixed-capacity fake I2C and GPIO backends. They cover typed device identity, single-register and block reads, transaction error counting, SI scaling, separate sample timestamps, saturation flags, invalid-input fail-safe behavior and LED timing. Electrical pin behavior and sensor sign/scale still require the installed sensors and board.
