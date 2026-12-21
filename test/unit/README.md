# Host unit tests

## Responsibility

This directory contains fast host-side unit tests for flight libraries, middleware and modules. Hardware-facing code should use injected fakes/mocks; tests must not require a physical board.

## Build and run

From the repository root, configure with CMake, build, then run `ctest --test-dir build --output-on-failure`. See `cmake/README.md` for prerequisites and the exact commands. GoogleTest is fetched at configure time on a clean build.

## Test rules

- Use C++17 and keep warnings as errors.
- Keep tests deterministic; use a fake clock for time-dependent behavior.
- Host tests use ASan/UBSan with GCC or Clang when `SHAHBAZ_ENABLE_SANITIZERS=ON`.
- Register tests through `shahbaz_add_unit_test` so CTest discovery and common flags remain consistent.

## Initial smoke test

`smoke_test.cpp` checks the C++17 toolchain and one GoogleTest assertion. It is infrastructure validation, not evidence that flight behavior is implemented.
