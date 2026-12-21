# CMake build support

## Purpose

The root `CMakeLists.txt` selects an ESP-IDF project when `IDF_PATH` is set and host CMake/CTest otherwise. `ShahbazBuild.cmake` holds shared C++17, warning, exception/RTTI and test helpers.

## Host build

Requirements: CMake 3.20 or newer, a C++17 GCC/Clang toolchain, Git and network access on the first configure so CMake FetchContent can download GoogleTest v1.18.0. The GoogleTest release tag and its C++17 requirement are listed in the [official release notes](https://github.com/google/googletest/releases).

```powershell
cmake -S . -B build -DSHAHBAZ_BUILD_HOST=ON -DSHAHBAZ_ENABLE_SANITIZERS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

ASan and UBSan are enabled for GCC/Clang test targets. MSVC gets strict warning, no-RTTI and no-exception flags, but does not provide the requested UBSan path; use GCC/Clang to meet the sanitizer acceptance criterion. ESP-IDF configuration is selected by its normal environment (`IDF_PATH`) and remains separate from the host test graph.

## CMake helpers

- `shahbaz_add_library(target sources...)`: library target with the flight C++ options.
- `shahbaz_add_module(target sources...)`: module library with the same options.
- `shahbaz_add_unit_test(target SOURCES ... [LIBRARIES ...])`: GoogleTest executable registered with CTest and sanitizer flags.
