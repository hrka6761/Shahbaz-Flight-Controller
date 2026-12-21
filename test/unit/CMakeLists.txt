shahbaz_configure_googletest()

shahbaz_add_unit_test(shahbaz_smoke_test
    SOURCES smoke_test.cpp)

shahbaz_add_unit_test(shahbaz_board_config_test
    SOURCES board_config_test.cpp)
target_include_directories(shahbaz_board_config_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../boards/esp32s3_n16r8/include")

shahbaz_add_unit_test(shahbaz_platform_contracts_test
    SOURCES platform_contracts_test.cpp)
target_include_directories(shahbaz_platform_contracts_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")
