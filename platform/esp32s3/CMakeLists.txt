idf_component_register(
    SRCS "EspHrt.cpp" "EspGpio.cpp" "EspI2cBus.cpp" "EspNvsStorage.cpp" "EspRtos.cpp" "EspPwmTimer.cpp"
         "DtlsServer.cpp"
    INCLUDE_DIRS "." "../include"
    REQUIRES esp32s3_n16r8 esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_timer nvs_flash
        esp_wifi esp_event esp_netif lwip mbedtls freertos wifi_link)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -Wshadow -fno-exceptions -fno-rtti)
