/**
 * @file AppRuntime.cpp
 * @brief Ordered platform bring-up and WorkQueue lifecycle.
 */
#include "AppRuntime.hpp"

#include "esp_log.h"
#include "esp_psram.h"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::app {
namespace {
constexpr char kTag[] = "ShahbazBoot";
constexpr std::uint32_t kQueueStackBytes = 4096U;
constexpr std::uint32_t kQueuePriority = 10U;
constexpr std::uint32_t kStartupTimeoutUs = 1000000U;
} // namespace

AppRuntime::AppRuntime() noexcept
    : i2c_queue_(i2c_queue_mutex_),
      estimator_queue_(estimator_queue_mutex_),
      rate_queue_(rate_queue_mutex_),
      flight_queue_(flight_queue_mutex_),
      comms_queue_(comms_queue_mutex_),
      system_queue_(system_queue_mutex_),
      i2c_runner_(i2c_queue_, rtos_, {
          "wq_i2c0", kQueueStackBytes, kQueuePriority, -1, kStartupTimeoutUs}),
      estimator_runner_(estimator_queue_, rtos_, {
          "wq_estimator", kQueueStackBytes, kQueuePriority, -1, kStartupTimeoutUs}),
      rate_runner_(rate_queue_, rtos_, {
          "wq_rate", kQueueStackBytes, kQueuePriority, -1, kStartupTimeoutUs}),
      flight_runner_(flight_queue_, rtos_, {
          "wq_flight", kQueueStackBytes, kQueuePriority, -1, kStartupTimeoutUs}),
      comms_runner_(comms_queue_, rtos_, {
          "wq_comms", 6144U, kQueuePriority, -1, kStartupTimeoutUs}),
      system_runner_(system_queue_, rtos_, {
          "wq_system", kQueueStackBytes, kQueuePriority, -1, kStartupTimeoutUs}),
      status_leds_(gpio_),
      topics_(topic_data_mutex_, topic_callback_mutex_),
      status_led_work_item_(system_queue_, status_leds_, topics_.led_control)
{
    runners_ = {{
        &i2c_runner_,
        &estimator_runner_,
        &rate_runner_,
        &flight_runner_,
        &comms_runner_,
        &system_runner_
    }};
}

AppRuntime::~AppRuntime()
{
    stop();
}

bool AppRuntime::register_queues() noexcept
{
    if (queues_registered_) {
        return true;
    }
    using middleware::work_queue::WorkQueueId;
    using middleware::work_queue::WorkQueueStatus;
    const bool ok =
        queue_manager_.register_queue(WorkQueueId::I2c0, i2c_queue_) == WorkQueueStatus::Ok &&
        queue_manager_.register_queue(WorkQueueId::Estimator, estimator_queue_) == WorkQueueStatus::Ok &&
        queue_manager_.register_queue(WorkQueueId::RateControl, rate_queue_) == WorkQueueStatus::Ok &&
        queue_manager_.register_queue(WorkQueueId::FlightControl, flight_queue_) == WorkQueueStatus::Ok &&
        queue_manager_.register_queue(WorkQueueId::Comms, comms_queue_) == WorkQueueStatus::Ok &&
        queue_manager_.register_queue(WorkQueueId::System, system_queue_) == WorkQueueStatus::Ok;
    queues_registered_ = ok;
    return ok;
}

void AppRuntime::stop_started_runners() noexcept
{
    while (started_runner_count_ > 0U) {
        --started_runner_count_;
        (void)runners_[started_runner_count_]->stop(kStartupTimeoutUs);
    }
}

esp_err_t AppRuntime::start() noexcept
{
    if (started_) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!topic_data_mutex_.valid() || !topic_callback_mutex_.valid() ||
        !i2c_queue_mutex_.valid() || !estimator_queue_mutex_.valid() ||
        !rate_queue_mutex_.valid() || !flight_queue_mutex_.valid() ||
        !comms_queue_mutex_.valid() || !system_queue_mutex_.valid()) {
        return ESP_ERR_NO_MEM;
    }

    if (status_leds_.init() != platform::GpioStatus::Ok) {
        return ESP_FAIL;
    }

    if (!register_queues()) {
        return ESP_ERR_INVALID_STATE;
    }

    for (esp32s3::EspWorkQueueRunner* const runner : runners_) {
        const platform::RtosStatus status = runner->start();
        if (status != platform::RtosStatus::Ok) {
            stop_started_runners();
            return ESP_FAIL;
        }
        ++started_runner_count_;
    }

    if (status_led_work_item_.start() !=
        middleware::work_queue::WorkQueueStatus::Ok) {
        stop_started_runners();
        return ESP_FAIL;
    }

    started_ = true;

    // PSRAM is a board-profile requirement. Do not silently run with a
    // different heap layout if the configured memory profile is absent.
    if (!esp_psram_is_initialized()) {
        ESP_LOGE(kTag, "PSRAM not initialized; flight modules remain stopped");
        return ESP_ERR_NOT_SUPPORTED;
    }

    // Parameter NVS is opened without automatic erase on version/full errors.
    // Wi-Fi PSKs are deliberately not stored in this unencrypted parameter namespace.
    const esp_err_t nvs_error = parameter_storage_.init();
    if (nvs_error != ESP_OK) {
        ESP_LOGE(kTag, "Parameter NVS init failed: %s", esp_err_to_name(nvs_error));
        return nvs_error;
    }

    const esp_err_t i2c_error = i2c_bus_.init(true);
    if (i2c_error != ESP_OK) {
        ESP_LOGE(kTag, "I2C bus init failed: %s", esp_err_to_name(i2c_error));
        return i2c_error;
    }

    platform_ready_ = true;
    ESP_LOGI(kTag, "Platform infrastructure ready; flight modules are not armed or enabled");
    return ESP_OK;
}

void AppRuntime::stop() noexcept
{
    if (!started_) {
        return;
    }
    (void)status_led_work_item_.stop();
    stop_started_runners();
    started_ = false;
    platform_ready_ = false;
}

} // namespace shahbaz::app
