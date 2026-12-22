/**
 * @file app_main.cpp
 * @brief Fail-closed diagnostic boot. Flight outputs remain unavailable.
 */

#include "EspI2cBus.hpp"
#include "EspNvsStorage.hpp"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "shahbaz/board_config.hpp"
#include "shahbaz/platform/hrt.hpp"

namespace {
constexpr const char* kTag = "shahbaz_boot";

[[noreturn]] void stop_without_actuators(const char* stage, esp_err_t error)
{
    ESP_LOGE(kTag, "Boot stopped at %s: %s; ESC outputs were never configured",
             stage, esp_err_to_name(error));
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}
} // namespace

/** @brief Initializes only non-actuator platform resources. Flight remains disabled. */
extern "C" void app_main()
{
    esp_chip_info_t chip{};
    esp_chip_info(&chip);
    if (chip.model != CHIP_ESP32S3) stop_without_actuators("chip model", ESP_ERR_NOT_SUPPORTED);
    if (!esp_psram_is_initialized()) stop_without_actuators("PSRAM", ESP_ERR_INVALID_STATE);
    ESP_LOGI(kTag, "ESP32-S3 cores=%d internal_free=%u uptime_us=%llu",
             chip.cores, static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned long long>(shahbaz::platform::hrt_absolute_time()));

    static shahbaz::esp32s3::EspNvsStorage storage;
    const esp_err_t nvs_error = storage.init();
    if (nvs_error != ESP_OK) stop_without_actuators("NVS", nvs_error);

    static shahbaz::esp32s3::EspI2cBus bus;
    const esp_err_t i2c_error = bus.init(false);
    if (i2c_error != ESP_OK) stop_without_actuators("I2C", i2c_error);

    // Sensor, estimator, controller, link and ESC startup require the verified
    // hardware configuration and a complete supervised task graph.
    ESP_LOGW(kTag, "Non-actuator HAL ready; flight disabled, ESC outputs unconfigured");
}
