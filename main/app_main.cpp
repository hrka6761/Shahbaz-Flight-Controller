/**
 * @file app_main.cpp
 * @brief ESP-IDF entry point; all flight functionality is gated by AppRuntime.
 */
#include "AppRuntime.hpp"

#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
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
            "Safe boot stopped: %s. Started workers were rolled back; flight and motor outputs remain disabled.",
            esp_err_to_name(status));
    } else {
        ESP_LOGI(
            kTag,
            "Application runtime started. Sensor calibration and barometer ground reference are not provisioned, so Arm remains inhibited. Wi-Fi/DTLS and PWM/ESC outputs remain disabled pending secure provisioning and hardware acceptance.");
    }

    // Register the supervisor only after startup, so a long sensor/NVS
    // initialization sequence is not mistaken for a stalled runtime task.
    const esp_err_t watchdog_status = esp_task_wdt_add(nullptr);
    const bool watchdog_registered = watchdog_status == ESP_OK;
    if (!watchdog_registered) {
        ESP_LOGE(kTag, "Failed to register app_main with Task Watchdog: %s",
                 esp_err_to_name(watchdog_status));
    }

    // The application runtime is static-lifetime. This task supervises the
    // WorkQueue runners and periodically emits stack/CPU diagnostic snapshots.
    constexpr std::uint64_t kMetricsIntervalUs = 10000000U;
    std::uint64_t next_metrics_us =
        static_cast<std::uint64_t>(esp_timer_get_time()) + kMetricsIntervalUs;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
        if (watchdog_registered && esp_task_wdt_reset() != ESP_OK) {
            ESP_LOGE(kTag, "app_main Task Watchdog reset failed");
        }

        const std::uint64_t now_us =
            static_cast<std::uint64_t>(esp_timer_get_time());
        if (now_us >= next_metrics_us) {
            runtime.report_runtime_metrics();
            next_metrics_us = now_us + kMetricsIntervalUs;
        }
    }
}
