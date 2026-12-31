shahbaz_configure_googletest()

find_package(Threads REQUIRED)

shahbaz_add_library(shahbaz_host_platform STATIC
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/host/Hrt.cpp")
target_include_directories(shahbaz_host_platform PUBLIC
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include")

shahbaz_add_unit_test(shahbaz_smoke_test
    SOURCES smoke_test.cpp)

shahbaz_add_unit_test(shahbaz_board_config_test
    SOURCES board_config_test.cpp)
target_include_directories(shahbaz_board_config_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../boards/esp32s3_n16r8/include")

shahbaz_add_unit_test(shahbaz_platform_contracts_test
    SOURCES platform_contracts_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_platform_contracts_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

add_test(NAME Platform.PublicHeadersAreHardwareIndependent
    COMMAND "${CMAKE_COMMAND}"
        "-DSHAHBAZ_PLATFORM_INCLUDE_DIR=${CMAKE_CURRENT_LIST_DIR}/../../platform/include/shahbaz/platform"
        -P "${CMAKE_CURRENT_LIST_DIR}/platform_headers_check.cmake")

shahbaz_add_unit_test(shahbaz_mathlib_test
    SOURCES mathlib_test.cpp)
target_include_directories(shahbaz_mathlib_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include")

shahbaz_add_unit_test(shahbaz_systemlib_test
    SOURCES systemlib_test.cpp)
target_include_directories(shahbaz_systemlib_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/systemlib/include")

shahbaz_add_unit_test(shahbaz_messages_test
    SOURCES messages_test.cpp)
target_include_directories(shahbaz_messages_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg")

shahbaz_add_unit_test(shahbaz_uorb_test
    SOURCES uorb_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_uorb_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_uorb_safety_test
    SOURCES uorb_safety_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_uorb_safety_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_work_queue_test
    SOURCES work_queue_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_work_queue_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_parameters_test
    SOURCES parameters_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_parameters_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/parameters/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_drivers_test
    SOURCES drivers_test.cpp)
target_include_directories(shahbaz_drivers_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/drivers/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_sensor_calibration_test
    SOURCES sensor_calibration_test.cpp)
target_include_directories(shahbaz_sensor_calibration_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/sensor_calibration/include")

shahbaz_add_unit_test(shahbaz_pid_test
    SOURCES pid_test.cpp)
target_include_directories(shahbaz_pid_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/pid/include")

shahbaz_add_unit_test(shahbaz_control_allocation_test
    SOURCES control_allocation_test.cpp)
target_include_directories(shahbaz_control_allocation_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/control_allocation/include")

shahbaz_add_unit_test(shahbaz_mpu6050_test
    SOURCES mpu6050_test.cpp)
target_include_directories(shahbaz_mpu6050_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/drivers/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/drivers/imu/mpu6050/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_ms5611_test
    SOURCES ms5611_test.cpp)
target_include_directories(shahbaz_ms5611_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/drivers/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/drivers/barometer/ms5611/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_vl53l0x_test
    SOURCES vl53l0x_test.cpp)
target_include_directories(shahbaz_vl53l0x_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/drivers/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/drivers/distance_sensor/vl53l0x/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_sht30_test
    SOURCES sht30_test.cpp)
target_include_directories(shahbaz_sht30_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/systemlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/drivers/hygrometer/sht30/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_pwm_out_test
    SOURCES pwm_out_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_pwm_out_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/drivers/pwm_out/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/control_allocation/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_pwm_out_work_item_test
    SOURCES pwm_out_work_item_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_pwm_out_work_item_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../main"
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/drivers/pwm_out/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_status_leds_test
    SOURCES status_leds_test.cpp)
target_include_directories(shahbaz_status_leds_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/drivers/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/drivers/lights/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_sensors_test
    SOURCES sensors_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_sensors_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/sensor_calibration/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/sensors/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_ekf_core_test
    SOURCES ekf_core_test.cpp)
target_include_directories(shahbaz_ekf_core_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/systemlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/ekf/core/include")

shahbaz_add_unit_test(shahbaz_ekf_module_test
    SOURCES ekf_module_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_ekf_module_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/systemlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/ekf/core/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/ekf/aid_sources/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/ekf/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_land_detector_test
    SOURCES land_detector_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_land_detector_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/land_detector/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_mc_rate_control_test
    SOURCES mc_rate_control_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_mc_rate_control_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/pid/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/mc_rate_control/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_mc_att_control_test
    SOURCES mc_att_control_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_mc_att_control_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/mc_att_control/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_mc_pos_control_test
    SOURCES mc_pos_control_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_mc_pos_control_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/mc_pos_control/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_flight_mode_manager_test
    SOURCES flight_mode_manager_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_flight_mode_manager_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/flight_mode_manager/tasks/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_control_allocator_module_test
    SOURCES control_allocator_module_test.cpp)
target_include_directories(shahbaz_control_allocator_module_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/control_allocation/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/control_allocator/include")

shahbaz_add_unit_test(shahbaz_control_allocator_closed_loop_test
    SOURCES control_allocator_closed_loop_test.cpp)
target_include_directories(shahbaz_control_allocator_closed_loop_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/control_allocation/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/control_allocator/include")

shahbaz_add_unit_test(shahbaz_flight_control_closed_loop_integration_test
    SOURCES flight_control_closed_loop_integration_test.cpp)
target_include_directories(shahbaz_flight_control_closed_loop_integration_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/control_allocation/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/mathlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/pid/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/systemlib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/control_allocator/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/ekf/aid_sources/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/ekf/core/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/flight_mode_manager/tasks/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/mc_att_control/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/mc_pos_control/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/mc_rate_control/include")

shahbaz_add_unit_test(shahbaz_main_app_work_items_test
    SOURCES main_app_work_items_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_main_app_work_items_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../main"
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/lib/control_allocation/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/control_allocator/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/manual_control/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/flight_mode_manager/tasks/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_wifi_telemetry_work_item_test
    SOURCES wifi_telemetry_work_item_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_wifi_telemetry_work_item_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../main"
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/wifi_link/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")
target_include_directories(shahbaz_wifi_telemetry_work_item_test SYSTEM PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../third_party/mavlink")

shahbaz_add_unit_test(shahbaz_manual_control_test
    SOURCES manual_control_test.cpp)
target_include_directories(shahbaz_manual_control_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/manual_control/include")

shahbaz_add_unit_test(shahbaz_health_checks_test
    SOURCES health_checks_test.cpp)
target_include_directories(shahbaz_health_checks_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/commander/health_checks/include")

shahbaz_add_unit_test(shahbaz_commander_test
    SOURCES commander_test.cpp
    LIBRARIES Threads::Threads)
target_include_directories(shahbaz_commander_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/uorb/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/middleware/work_queue/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/commander/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/commander/health_checks/include"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/commander/failsafe/include"
    "${CMAKE_CURRENT_LIST_DIR}/fakes")

shahbaz_add_unit_test(shahbaz_mavlink_protocol_test
    SOURCES mavlink_protocol_test.cpp)
target_include_directories(shahbaz_mavlink_protocol_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/wifi_link/include")
# Generated MAVLink headers are upstream third-party code. Keep project headers
# under -Werror while treating upstream implementation warnings as system code.
target_include_directories(shahbaz_mavlink_protocol_test SYSTEM PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../third_party/mavlink")

shahbaz_add_unit_test(shahbaz_mavlink_message_mapping_test
    SOURCES mavlink_message_mapping_test.cpp)
target_include_directories(shahbaz_mavlink_message_mapping_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/wifi_link/include")
target_include_directories(shahbaz_mavlink_message_mapping_test SYSTEM PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../third_party/mavlink")


shahbaz_add_unit_test(shahbaz_wifi_link_core_test
    SOURCES wifi_link_core_test.cpp)
target_include_directories(shahbaz_wifi_link_core_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/wifi_link/include")
target_include_directories(shahbaz_wifi_link_core_test SYSTEM PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../third_party/mavlink")


shahbaz_add_unit_test(shahbaz_mavlink_telemetry_encoder_test
    SOURCES mavlink_telemetry_encoder_test.cpp)
target_include_directories(shahbaz_mavlink_telemetry_encoder_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../msg"
    "${CMAKE_CURRENT_LIST_DIR}/../../src/modules/wifi_link/include")
target_include_directories(shahbaz_mavlink_telemetry_encoder_test SYSTEM PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../third_party/mavlink")


shahbaz_add_unit_test(shahbaz_wifi_credentials_test
    SOURCES wifi_credentials_test.cpp)
target_include_directories(shahbaz_wifi_credentials_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../platform/include")
