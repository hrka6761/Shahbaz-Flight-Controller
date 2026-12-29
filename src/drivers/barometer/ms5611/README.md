# MS5611 Barometer Driver

The driver supports the MS5611 at either 7-bit I2C address 0x77 or 0x76.
It reads all eight 16-bit PROM words, verifies CRC-4, rejects empty calibration,
and obtains the 24-bit ADC result through the ADC-read command (0x00).

## Nonblocking acquisition

MS5611WorkItem implements the complete state machine on the I2C WorkQueue:

1. Send reset (0x1E) and wait 3.0 ms before reading PROM.
2. Start D2 temperature conversion, wait for the selected OSR, then read ADC.
3. Start D1 pressure conversion, wait, read ADC, and apply first-/second-order
   temperature compensation.
4. Emit one msg::SensorBaro only after a fully valid D2/D1 pair.

No task sleeps. Each conversion delay is a queued deadline with margin above
the datasheet maximum: OSR1024 uses 2.5 ms (2.28 ms maximum) and OSR2048 uses
5.0 ms (4.54 ms maximum). The worker also supports OSR256, OSR512, and OSR4096.

The callback runs in WorkQueue task context. Connect it to uORB by publishing
the supplied message with Topic<msg::SensorBaro>::publish(). Pressure is in
Pa, temperature is in °C, and both timestamps use the monotonic microsecond
clock. Invalid PROM, NACK/bus failures, zero ADC values, and out-of-range
compensation values stop the worker and never produce a valid barometer sample.

## Verification

Host tests cover the datasheet reference vector, second-order corrections below
20 °C and below -15 °C, both I2C addresses, PROM CRC, NACK/zero ADC behavior,
reset delay, and the complete D2 → D1 WorkQueue sequence.
