# MS5611 Driver Core

The core supports reset, PROM reads with CRC-4, nonblocking D2/D1 conversion command stages, 24-bit ADC reads, and first/second-order compensation from the MS5611 datasheet. At OSR1024, the caller schedules each ADC read after the conversion delay; this driver never sleeps or blocks between phases. The compensation helper is pure and can be tested using datasheet vectors.

Pressure output is Pa and temperature is °C. PROM/ADC errors and zero ADC readings are rejected. Integration still needs the WorkQueue state machine to publish `SensorBaro` after a complete D2/D1 pair.
