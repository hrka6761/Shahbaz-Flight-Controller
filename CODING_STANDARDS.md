# Shahbaz Flight Controller — C++ Coding Standards

## 1. Scope and language baseline

These rules apply to production C++ in the Shahbaz Flight Controller firmware, including portable libraries, middleware, drivers, modules, and ESP32-S3 platform code.

- The project language baseline is **C++17**. Do not use C++20/23 features unless the project baseline and ESP-IDF toolchain are deliberately changed and verified.
- CMake disables compiler-specific C++ extensions.
- The project uses strict warnings and treats warnings as errors.
- Flight code is built without C++ exceptions and RTTI.

The current CMake configuration is the executable source for compiler options. Keep this document synchronized with cmake/ShahbazBuild.cmake.

## 2. Required compiler policy

The shared build helpers currently apply:

**GCC / Clang**
~~~text
-std=c++17
-Wall -Wextra -Werror -Wshadow
-fno-exceptions -fno-rtti
~~~

CMake expresses the language level with cxx_std_17 and disables compiler extensions.

**MSVC**
~~~text
/W4 /WX /permissive- /GR- /EHs-c-
~~~

ASan and UBSan are enabled for supported GCC/Clang Host test targets when SHAHBAZ_ENABLE_SANITIZERS=ON. MSVC does not provide the UBSan path required by the project's Host acceptance criteria; use GCC or Clang for ASan+UBSan verification.

Do not weaken warnings, sanitizer settings, or exception/RTTI restrictions merely to make a build pass. Fix the underlying issue or document and review a narrowly scoped, justified exception.

## 3. Real-time and memory rules

### 3.1 No unbounded allocation in flight paths

- Do not call malloc, calloc, realloc, free, new, or delete from an ISR, periodic flight-control callback, estimator update, or other flight-critical path.
- After system initialization is complete, flight-critical paths must not allocate or free heap memory.
- Prefer static storage, fixed-capacity objects, caller-owned buffers, and bounded stack objects.
- Avoid allocating standard-library facilities in real-time paths, including dynamically growing containers and dynamically allocated strings/functions.
- Any startup-time allocation must be explicit, bounded, checked for failure, and completed before actuator enable. Prefer fixed allocation even during startup.
- Never hide allocation inside logging, formatting, callbacks, convenience wrappers, or error reporting used by real-time code.

Suitable fixed-capacity examples include std::array, fixed-size message structures, and the project's fixed-capacity queues. Do not assume a standard-library type is allocation-free without checking its operations and implementation.

### 3.2 Bounded execution

- Every periodic callback and ISR must have bounded execution time and bounded iteration counts.
- Do not use unbounded loops, recursive algorithms, blocking I/O, sleeps, or waits in flight-control callbacks.
- Do not perform sensor bus transactions, flash writes, network operations, or verbose logging inside high-rate control callbacks.
- Separate slow work from high-rate control work using the appropriate queue/task.
- Avoid priority inversion and lock contention. Define lock ownership and acquisition order when more than one lock is required.
- Measure worst-case execution time, scheduling latency, stack high-water marks, and CPU load on target hardware before making real-time claims.

### 3.3 ISR rules

An ISR must be short and non-blocking:

- Capture the minimum required event/timestamp and notify or schedule task-context work using an ISR-safe platform/FreeRTOS mechanism.
- Do not allocate memory, block, take an ordinary task mutex, perform I2C/SPI transactions, or run estimation/control algorithms in an ISR.
- Do not call ordinary logging or publish/subscribe callbacks from an ISR unless the API explicitly documents ISR safety.
- Use only the matching FromISR RTOS APIs where required, and follow their yield/context rules.
- Defer processing to a task or WorkQueue.

### 3.4 Synchronization

- Use the platform synchronization contracts; do not introduce ESP-IDF or FreeRTOS types into portable libraries or public platform-independent headers.
- volatile is not a thread-synchronization primitive. Use the appropriate atomic, mutex, or critical-section contract.
- Keep critical sections short. Never call unknown callbacks while holding a lock.
- Document whether each API is safe in task context, ISR context, or both.
- Respect uORB callback restrictions: callbacks are synchronous in the current implementation and must not re-enter publication or registration operations on the same topic while dispatch is locked.
- A queue must have a clearly defined consumer model. The intended WorkQueue model is one serialized consumer per queue.

## 4. C++ language and API rules

- Use enum class for state, mode, reason, and protocol values.
- Prefer constexpr and const for compile-time constants and immutable data.
- Prefer std::array and fixed-size structures over dynamically sized containers in firmware paths.
- Use explicit-width integer types (std::uint8_t, std::uint32_t, std::uint64_t, etc.) for protocol fields, registers, counters, timestamps, and hardware-facing values.
- Make narrowing and signed/unsigned conversions explicit; do not suppress conversion warnings with casts that conceal a range problem.
- Prefer references or pointer-plus-length pairs for non-owning access. Document ownership, lifetime, and nullability.
- Keep interfaces small and explicit. Use dependency injection for clocks, buses, synchronization, storage, and other hardware-facing services so portable code remains testable.
- Use RAII for deterministic release of locks and other task-context resources, but do not introduce a heap-owning abstraction into a real-time path.
- Do not use exceptions. Return explicit status values, error enums, or validated result structures.
- Do not use RTTI, dynamic_cast, or typeid. Use typed interfaces, tagged unions, or explicit state instead.
- Avoid macros for constants, functions, and control flow. Macros are acceptable when required for platform/compiler integration or include protection.
- Do not write using namespace in header files.
- Public functions should document preconditions, postconditions, error behavior, thread context, and ownership when these are not obvious from the type signature.

### 4.1 Naming and formatting

- Types and class names: PascalCase.
- Functions, methods, and local variables: use the established style of the surrounding component; new APIs should use one consistent convention within that component.
- Constants: use the component's established constant convention (for example, kMaximumAgeUs).
- Names must communicate units, coordinate frame, validity, and ownership where ambiguity is possible (for example, timestamp_sample_us, altitude_m, vertical_velocity_m_s).
- Use four spaces for indentation; do not mix tabs and spaces.
- Keep one logical responsibility per function. Extract code when it improves boundedness, testability, or clarity; do not split a simple operation into needless wrappers.
- Use braces for conditional and loop bodies, including single-statement bodies.
- Keep lines and functions readable; avoid clever expressions in safety-critical logic.

## 5. Units, frames, and numerical validity

### 5.1 Coordinate frames

- Local navigation frame is **NED** (North, East, Down); positive vertical z is down.
- Vehicle body frame is **FRD** (Forward, Right, Down).
- Frame conversions must be explicit and use the project's math/rotation utilities. Never infer a frame from variable order or sign.
- Clearly distinguish local NED position z, altitude relative to takeoff (positive up for display/control interfaces where specified), and height above ground (HAGL).

### 5.2 Units

Use SI units internally and make non-obvious units explicit:

| Quantity | Unit |
|---|---|
| Distance / position | m |
| Linear velocity | m/s |
| Acceleration | m/s² |
| Angle | rad |
| Angular velocity | rad/s |
| Pressure | Pa |
| Time/timestamps | monotonic µs (uint64_t) |
| PWM pulse width | µs |
| Temperature | Explicitly documented °C or K at each interface |

Do not mix degrees and radians, seconds and microseconds, raw ADC/register counts and converted physical quantities, or pressure and altitude without an explicit conversion.

### 5.3 Invalid and stale data

- Initialize messages and state so they cannot be mistaken for valid flight data.
- Use explicit validity/state flags and the project's invalid-value convention; invalid floating-point measurements use NAN where specified by the message contract.
- Check floating-point input with std::isfinite before using it in control or estimation.
- Check timestamp freshness using monotonic sample timestamps. Reject future timestamps, stale samples, invalid ranges, and impossible state transitions.
- Never reuse the previous measurement as if it were a new sample. If a source is invalid, mark that source unavailable and follow the documented estimator/failsafe policy.
- Validate before clamping. Clamping must not turn NaN, stale, or structurally invalid input into an apparently valid command.
- Bound estimator covariance, integrator state, setpoints, and actuator outputs according to their owning module's documented limits.

## 6. Platform and hardware isolation

- Portable code must include only portable project interfaces and standard C++ headers.
- ESP-IDF, FreeRTOS, register definitions, and vendor SDK headers belong in platform-specific implementation files or private headers under platform/esp32s3/.
- Drivers communicate through platform contracts such as I2C/GPIO; they do not call vendor APIs directly.
- Use unshifted 7-bit I2C addresses. Handle NACK, timeout, invalid argument, and bus errors explicitly.
- Buffers passed through platform interfaces are caller-owned, fixed-capacity pointer/length pairs unless a contract explicitly states otherwise.
- PWM pulse widths are expressed in microseconds. ESC arming, idle, active, and disarmed policies belong to the higher-level actuator/Commander contract, not the generic PWM timer interface.
- Do not assume physical pin mapping, sensor address straps, electrical levels, pull-ups, BEC capacity, motor order, or sensor orientation without the hardware document and required measurements.
- Do not hard-code FreeRTOS core affinity or task timing based only on a Host build.

## 7. Error handling and safety behavior

- Fail closed: uncertain state, failed initialization, invalid configuration, missing health data, or expired commands must not enable an actuator.
- Every error path must leave outputs in a defined safe state and expose enough status to diagnose the failure without destabilizing the real-time path.
- Do not ignore return values from hardware, storage, synchronization, or actuator operations when failure affects safety.
- Do not silently retry forever in a high-priority loop. Use bounded retries, timeouts, and a documented transition to a safe state.
- Keep communications failsafe, sensor failsafe, estimator validity, and actuator failure policies distinct. Apply the behavior defined in the PRD and Task List; do not invent alternate thresholds in code.
- Only Commander (or its explicitly designated safety authority) grants arming. Modules must not directly bypass the arming gate.
- Disarmed outputs must be safe from boot, during startup failure, and whenever the arming permit is withdrawn.
- SHT30 telemetry is not a flight-sensor arming prerequisite. Required flight-sensor checks are defined in the Task List.
- Never infer flight readiness from successful compilation or Host tests.

## 8. Comments and documentation

Follow the project's three-level documentation model.

### Level 1 — Repository documents

Root documents define system-wide contracts:
- README.md: project purpose, repository map, build entry points, and links to authoritative documents.
- ARCHITECTURE.md: system layers, dependencies, data flow, execution model, and implementation status.
- CODING_STANDARDS.md: language, real-time, memory, safety, and documentation rules.

### Level 2 — Module README

Each non-trivial module directory should contain a README.md describing:
- responsibility and non-responsibilities;
- public interfaces and dependencies;
- message/data contracts, units, frames, and ownership;
- execution context, timing, and thread-safety;
- failure behavior and safety implications;
- build/test instructions and known gaps.

Do not duplicate the full PRD, board wiring, or global coding rules. Link to the authoritative source instead.

### Level 3 — File/API documentation

- Use a Doxygen file header for non-trivial source/header files (@file, concise @brief, and relevant ownership/context notes).
- Document public classes and functions where their contract is not self-evident.
- Explain why safety checks, limits, ordering, or non-obvious math are required; do not narrate obvious syntax.
- Keep comments synchronized with behavior. Remove obsolete comments rather than preserving contradictory intent.

## 9. Testing and change workflow

Use test-first development: **Red → Green → Refactor**.

1. Write or update a test that captures the expected behavior and relevant failure cases.
2. Run the focused test and confirm it fails for the intended reason (Red).
3. Implement the smallest correct change (Green).
4. Refactor without changing behavior and rerun the focused test.
5. Run the relevant full Host suite and static checks.
6. Build the target when the change affects ESP-IDF integration or target configuration.
7. Record commands, commit, test results, logs, limitations, and required user acceptance in the Task Tracker or test report.

### 9.1 Test expectations

- Prefer deterministic Host tests with injected fake clocks, buses, storage, GPIO, synchronization, and transport.
- Test normal behavior, boundary conditions, invalid/non-finite values, stale/future timestamps, timeout/NACK, overflow, and failure recovery.
- Test concurrency and callback lifetime/ordering when shared state is involved.
- Exercise arming, disarming, link loss, sensor failure, stale command, and actuator invalidation paths.
- Run CTest with --output-on-failure; use ASan/UBSan for Host targets where supported. Use ThreadSanitizer separately where concurrency tasks require it and the toolchain supports it.
- A passing unit test does not replace HIL, electrical measurement, timing measurement, or user acceptance required by the task.

## 10. Review checklist

Before accepting a C++ change, verify:

- [ ] C++17 only; strict compiler warnings pass with no warnings.
- [ ] No exception, RTTI, or hidden heap allocation in prohibited paths.
- [ ] Execution time, loops, buffers, and queue use are bounded.
- [ ] ISR and task-context rules are respected.
- [ ] Units, NED/FRD frames, signs, timestamps, and validity are explicit.
- [ ] Invalid/stale/non-finite inputs fail safely and are tested.
- [ ] Hardware access is behind platform contracts.
- [ ] Arming, disarming, failsafe, and actuator behavior cannot be bypassed.
- [ ] Module and file documentation match the implementation.
- [ ] Relevant Host/target tests and required evidence are recorded.

## 11. Exceptions to this standard

A deviation requires a written rationale, scope, affected safety properties, alternative mitigation, and tests. It must be reviewed before merge and recorded in the relevant module documentation and Task Tracker. A deviation must never silently weaken a product safety requirement or a gate criterion.
