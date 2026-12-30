idf_component_register(
    SRCS "app_main.cpp" "AppRuntime.cpp"
    INCLUDE_DIRS
        "."
        "../msg"
        "../src/middleware/uorb/include"
        "../src/middleware/work_queue/include"
        "../src/lib/drivers/include"
        "../src/drivers/lights/include"
        "../src/drivers/imu/mpu6050/include"
        "../src/drivers/barometer/ms5611/include"
        "../src/drivers/distance_sensor/vl53l0x/include"
        "../src/drivers/hygrometer/sht30/include"
        "../src/modules/sensors/include"
        "../src/lib/sensor_calibration/include"
        "../src/lib/mathlib/include"
        "../src/lib/systemlib/include"
    REQUIRES esp32s3_n16r8 esp32s3 esp_hw_support esp_psram heap
        wifi_link)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -Wshadow -fno-exceptions -fno-rtti)
