# SHT30 temperature and humidity driver

This module reads the Sensirion SHT30 over the shared I²C bus. It publishes environmental temperature in °C and relative humidity in percent. It is not used for flight control, altitude estimation, or MS5611 temperature compensation.

## I²C configuration

- Default 7-bit address: `0x44` when ADDR is tied LOW.
- Alternate 7-bit address: `0x45` when ADDR is tied HIGH.
- The ADDR pin must not be left floating; the board wiring assigns the default address to ADDR=LOW.
- The I²C timeout is finite and defaults to 10 ms.

## Measurement sequence

`SHT30::start_measurement()` sends `0x24 0x00`: high-repeatability, single-shot, clock-stretching disabled. It returns immediately; it does not wait for conversion. `SHT30WorkItem` schedules the read after 15 ms (the datasheet maximum measurement duration for high repeatability). The WorkItem repeats samples at a default 100 ms period and does not sleep or busy-wait.

The sensor returns six bytes: temperature MSB/LSB/CRC followed by humidity MSB/LSB/CRC. Each 16-bit word is checked independently with the shared `crc8_sht30()` implementation (polynomial `0x31`, initial value `0xFF`). A failed CRC or I²C read increments the sensor error counter and the worker publishes an invalid `SensorHygrometer` with NaN payload defaults. The worker retries on the next period.

## Conversion

The validated raw values are converted using the Sensirion SHT3x formulas:

- `temperature_c = -45 + 175 * raw_temperature / 65535`
- `humidity_rh = 100 * raw_humidity / 65535`

Both timestamps use the monotonic microsecond clock: `timestamp_sample` is captured when the conversion command is sent and `timestamp` is captured when the completed response is read.

## Validation

Host tests use a Mock I²C device and FakeClock/WorkQueue. They cover command bytes, both supported addresses, invalid configuration, a known raw-value vector, separate temperature and humidity CRC failures, 0%/100% RH, NACK/error counting, the nonblocking 15 ms scheduling deadline, uORB publication, invalid-sample publication and recovery.

Reference: Sensirion, *Datasheet SHT3x-DIS*, sections 4.2–4.4 and Tables 4/9 (measurement command/timing, data frame/CRC and conversion).