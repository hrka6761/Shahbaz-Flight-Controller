# Root build entry point. Select the ESP-IDF project when invoked by IDF;
# otherwise configure the host-first CMake/CTest build.
cmake_minimum_required(VERSION 3.20)

if(DEFINED ENV{IDF_PATH} AND NOT SHAHBAZ_BUILD_HOST)
    set(EXTRA_COMPONENT_DIRS
        "${CMAKE_CURRENT_LIST_DIR}/boards/esp32s3_n16r8"
        "${CMAKE_CURRENT_LIST_DIR}/platform/esp32s3"
        "${CMAKE_CURRENT_LIST_DIR}/src/modules/wifi_link")
    set(SDKCONFIG_DEFAULTS
        "${CMAKE_CURRENT_LIST_DIR}/boards/esp32s3_n16r8/sdkconfig.defaults")
    include($ENV{IDF_PATH}/tools/cmake/project.cmake)
    project(shahbaz_flight_controller)
else()
    project(shahbaz_flight_controller VERSION 0.1.0 LANGUAGES CXX)
    set(CMAKE_CXX_EXTENSIONS OFF)
    option(SHAHBAZ_BUILD_HOST "Build the host libraries and unit tests" ON)
    option(SHAHBAZ_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ON)
    option(SHAHBAZ_ENABLE_THREAD_SANITIZER "Enable ThreadSanitizer (mutually exclusive with ASan/UBSan)" OFF)

    if(SHAHBAZ_ENABLE_THREAD_SANITIZER AND SHAHBAZ_ENABLE_SANITIZERS)
        message(FATAL_ERROR "ThreadSanitizer must be enabled separately: set SHAHBAZ_ENABLE_SANITIZERS=OFF.")
    endif()

    if(SHAHBAZ_ENABLE_THREAD_SANITIZER AND WIN32)
        message(FATAL_ERROR "ThreadSanitizer is not supported by the documented Clang host targets on Windows; use Linux or WSL.")
    endif()

    if(NOT SHAHBAZ_BUILD_HOST)
        message(FATAL_ERROR "Host build is disabled and ESP-IDF was not selected (set IDF_PATH).")
    endif()

    include(CTest)
    include(cmake/ShahbazBuild.cmake)

    if(BUILD_TESTING)
        add_subdirectory(test/unit)
    endif()
endif()
