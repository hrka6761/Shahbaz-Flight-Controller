idf_component_register(
    SRCS "app_main.cpp" "AppRuntime.cpp"
    INCLUDE_DIRS
        "."
        "../msg"
        "../src/middleware/uorb/include"
        "../src/middleware/work_queue/include"
        "../src/middleware/parameters/include"
        "../src/lib/drivers/include"
        "../src/drivers/lights/include"
        "../src/drivers/pwm_out/include"
        "../src/drivers/imu/mpu6050/include"
        "../src/drivers/barometer/ms5611/include"
        "../src/drivers/distance_sensor/vl53l0x/include"
        "../src/drivers/hygrometer/sht30/include"
        "../src/modules/sensors/include"
        "../src/modules/ekf/include"
        "../src/modules/ekf/core/include"
        "../src/modules/ekf/aid_sources/include"
        "../src/modules/land_detector/include"
        "../src/modules/manual_control/include"
        "../src/modules/commander/health_checks/include"
        "../src/modules/commander/failsafe/include"
        "../src/modules/commander/include"
        "../src/modules/flight_mode_manager/tasks/include"
        "../src/modules/mc_pos_control/include"
        "../src/modules/mc_att_control/include"
        "../src/modules/mc_rate_control/include"
        "../src/modules/control_allocator/include"
        "../src/lib/control_allocation/include"
        "../src/lib/pid/include"
        "../src/lib/sensor_calibration/include"
        "../src/lib/mathlib/include"
        "../src/lib/systemlib/include"
    REQUIRES esp32s3_n16r8 esp32s3 esp_hw_support esp_psram esp_system heap
        wifi_link)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -Wshadow -fno-exceptions -fno-rtti)
