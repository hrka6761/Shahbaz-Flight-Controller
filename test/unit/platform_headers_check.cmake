# Check all public platform headers for accidental OS/SDK coupling.
if(NOT DEFINED SHAHBAZ_PLATFORM_INCLUDE_DIR)
    message(FATAL_ERROR "SHAHBAZ_PLATFORM_INCLUDE_DIR must be set")
endif()
file(GLOB_RECURSE platform_headers
    "${SHAHBAZ_PLATFORM_INCLUDE_DIR}/*.hpp"
    "${SHAHBAZ_PLATFORM_INCLUDE_DIR}/*.h")
if(NOT platform_headers)
    message(FATAL_ERROR "No public platform headers found")
endif()
foreach(header IN LISTS platform_headers)
    file(STRINGS "${header}" include_lines REGEX "^ *# *include")
    foreach(line IN LISTS include_lines)
        if(line MATCHES "freertos/|driver/|esp_")
            message(FATAL_ERROR "Hardware-specific include in public platform header: ${header}: ${line}")
        endif()
    endforeach()
endforeach()
message(STATUS "All public platform headers are free of ESP-IDF/FreeRTOS driver includes")
