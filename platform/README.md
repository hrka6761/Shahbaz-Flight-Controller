# Platform contracts

## Responsibility

`include/shahbaz/platform/` contains hardware-independent contracts for time, RTOS synchronization/tasks, I²C, GPIO/ISR, PWM, key/value storage, Wi-Fi packet transport and logging. ESP-IDF and FreeRTOS headers must not appear here.

## Contracts and constraints

- Time values are monotonic microseconds (`hrt_abstime`, `uint64_t`); elapsed time clamps to zero if the supplied current time is earlier than the sample.
- Sensor and transport buffers are caller-owned, fixed-capacity and passed by pointer/length. Interfaces do not allocate memory.
- I²C addresses are unshifted 7-bit values and all operations report NACK, timeout and argument errors explicitly.
- GPIO ISR callbacks must be short and nonblocking. Mutexes and task synchronization are task-context contracts; their platform implementations document any ISR limitations.
- PWM pulse widths are microseconds. The platform layer does not define ESC-specific arm/idle policy.
- Storage writes are explicit and may be deferred by higher layers until disarmed.
- Wi-Fi transport moves opaque packets; framing, authentication, heartbeat and session ownership belong to `wifi_link`.

## Dependencies

This layer depends only on the C++ standard library. It does not depend on drivers, modules, ESP-IDF or FreeRTOS. Target implementations are provided by platform-specific code; deterministic host fakes live in `test/unit/fakes/fake_platform.hpp`.

## Build and verification

Host contracts are checked by `shahbaz_platform_contracts_test` via CMake/CTest. Tests cover fake monotonic time and overflow, elapsed-time underflow protection, mutex/LockGuard behavior, injected I²C timeout/NACK, GPIO state and typed storage. Run the standard host build from `cmake/README.md` once a Host C++ toolchain is installed.
