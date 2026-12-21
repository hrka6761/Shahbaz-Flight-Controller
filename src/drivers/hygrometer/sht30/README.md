# SHT30 Driver Core

The driver sends a nonblocking single-shot high-repeatability command and reads the six-byte temperature/humidity response after the caller's conversion delay (about 15 ms). Both two-byte words are checked with the shared SHT3x CRC-8 before conversion. Output units are °C and relative humidity percent; the sensor is environmental telemetry only and is not used to compensate MS5611.
