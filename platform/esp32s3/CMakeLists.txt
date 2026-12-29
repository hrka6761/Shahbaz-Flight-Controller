idf_component_register(
    SRCS "EspHrt.cpp" "EspGpio.cpp" "EspI2cBus.cpp" "EspNvsStorage.cpp" "EspRandom.cpp"
    INCLUDE_DIRS "." "../include"
    REQUIRES esp32s3_n16r8 esp_driver_gpio esp_driver_i2c esp_timer esp_hw_support nvs_flash)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -Wshadow -fno-exceptions -fno-rtti)
