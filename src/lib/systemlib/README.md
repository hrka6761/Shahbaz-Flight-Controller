# System library

## Responsibility and scope

`systemlib` contains small fixed-storage utilities shared by drivers and flight modules: time-based hysteresis, a static ring buffer, performance counters and CRC checksums. The headers do not depend on ESP-IDF, FreeRTOS or heap allocation.

## Behavior

- `Hysteresis` receives monotonic microsecond timestamps. A requested state is applied after its delay; requesting the current state cancels a pending transition, so a short bounce restarts the delay.
- `RingBuffer<T,N>` has compile-time capacity. `push` rejects writes while full; `push_overwrite` explicitly replaces the oldest item.
- `PerfCounter` supports count, elapsed-time and interval modes. Timing values use microseconds; mean is accumulated in `float`.
- `crc8_sht30` uses polynomial `0x31` and initial value `0xFF`. `crc16_ccitt` implements CRC-16/CCITT-FALSE with polynomial `0x1021` and initial value `0xFFFF`.

## Dependencies and verification

Only the C++17 standard library is required. Host tests in `test/unit/systemlib_test.cpp` cover hysteresis threshold/bounce/zero delay, ring-buffer full/overwrite/empty behavior, performance statistics and interval ordering, the SHT30 datasheet vector and CRC16 bit-error detection. Run via CMake/CTest as documented in `cmake/README.md` when a Host compiler is available.
