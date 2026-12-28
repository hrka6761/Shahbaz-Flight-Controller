# Shared CMake helpers for Shahbaz host libraries, modules and unit tests.

include(FetchContent)

function(shahbaz_apply_flight_options target)
    target_compile_features(${target} PUBLIC cxx_std_17)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /WX /permissive- /GR- /EHs-c-)
    else()
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Werror -Wshadow -fno-exceptions -fno-rtti)
    endif()
endfunction()

function(shahbaz_add_library target)
    add_library(${target} ${ARGN})
    shahbaz_apply_flight_options(${target})
endfunction()

function(shahbaz_add_module target)
    add_library(${target} ${ARGN})
    shahbaz_apply_flight_options(${target})
endfunction()

function(shahbaz_add_unit_test target)
    cmake_parse_arguments(TEST "" "" "SOURCES;LIBRARIES" ${ARGN})
    if(NOT TEST_SOURCES)
        message(FATAL_ERROR "shahbaz_add_unit_test(${target}) requires SOURCES")
    endif()

    add_executable(${target} ${TEST_SOURCES})
    target_compile_features(${target} PRIVATE cxx_std_17)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /WX /permissive- /GR- /EHs-c- /Zc:__cplusplus)
    else()
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Werror -Wshadow -fno-exceptions -fno-rtti)
    endif()
    target_link_libraries(${target} PRIVATE GTest::gtest_main shahbaz_host_platform ${TEST_LIBRARIES})

    if(SHAHBAZ_ENABLE_THREAD_SANITIZER AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -fsanitize=thread -fno-omit-frame-pointer -g -O1)
        target_link_options(${target} PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
    elseif(SHAHBAZ_ENABLE_THREAD_SANITIZER)
        message(FATAL_ERROR "ThreadSanitizer requires a supported GCC/Clang toolchain on a supported host OS.")
    elseif(SHAHBAZ_ENABLE_SANITIZERS AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    elseif(SHAHBAZ_ENABLE_SANITIZERS AND MSVC)
        message(WARNING "MSVC does not provide UBSan; disable SHAHBAZ_ENABLE_SANITIZERS or use GCC/Clang for ASan+UBSan.")
    endif()

    include(GoogleTest)
    gtest_discover_tests(${target})
endfunction()

function(shahbaz_configure_googletest)
    set(INSTALL_GTEST OFF CACHE BOOL "Disable GoogleTest install targets" FORCE)
    set(gtest_force_shared_crt ON CACHE BOOL "Use the shared MSVC runtime" FORCE)
    FetchContent_Declare(
        googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG v1.18.0
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(googletest)
endfunction()
