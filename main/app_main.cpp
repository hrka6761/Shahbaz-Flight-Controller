/**
 * @file app_main.cpp
 * @brief ESP-IDF entry point; all flight functionality is gated by AppRuntime.
 */
#include "AppRuntime.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
constexpr char kTag[] = "ShahbazBoot";
}

extern "C" void app_main(void)
{
    static shahbaz::app::AppRuntime runtime;
    const esp_err_t status = runtime.start();
    if (status != ESP_OK) {
        ESP_LOGE(
            kTag,
            "Safe boot infrastructure incomplete: %s. Flight modules and motor outputs remain disabled.",
            esp_err_to_name(status));
    } else {
        ESP_LOGI(
            kTag,
            "Platform and WorkQueue infrastructure ready. Flight modules remain gated pending sensor, estimator, controller and secure transport startup.");
    }

    // The application runtime is static-lifetime. The main task remains an
    // idle supervisor; all scheduled work is executed by dedicated WorkQueue
    // runner tasks. No motor output is enabled by this entry point.
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
}
