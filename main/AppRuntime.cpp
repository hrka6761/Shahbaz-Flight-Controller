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
    : i2c_queue_(i2c_queue_mutex_, &i2c_isr_critical_),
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
      imu_driver_(i2c_bus_, &gpio_, 12U, drivers::mpu6050::MPU6050::kDefaultAddress,
                   &i2c_isr_critical_),
      barometer_driver_(i2c_bus_),
      range_driver_(i2c_bus_, &gpio_, 13U),
      hygrometer_driver_(i2c_bus_),
      status_leds_(gpio_),
      topics_(topic_data_mutex_, topic_callback_mutex_),
      sensor_ingress_(topics_),
      imu_work_item_(
          i2c_queue_, imu_driver_, &clock_now, nullptr,
          &SensorIngress::imu_callback, &sensor_ingress_),
      barometer_work_item_(
          i2c_queue_, barometer_driver_, &clock_now, nullptr,
          &SensorIngress::barometer_callback, &sensor_ingress_),
      range_work_item_(
          i2c_queue_, range_driver_, &clock_now, nullptr,
          30U, 2000U, 100000U, 100000U,
          &SensorIngress::distance_callback, &sensor_ingress_),
      hygrometer_work_item_(
          i2c_queue_, hygrometer_driver_, &clock_now, nullptr,
          &SensorIngress::hygrometer_callback, &sensor_ingress_),
      sensor_health_work_item_(i2c_queue_, sensor_ingress_),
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
        stop();
        return ESP_ERR_NOT_SUPPORTED;
    }

    // Parameter NVS is opened without automatic erase on version/full errors.
    // Wi-Fi PSKs are deliberately not stored in this unencrypted parameter namespace.
    const esp_err_t nvs_error = parameter_storage_.init();
    if (nvs_error != ESP_OK) {
        ESP_LOGE(kTag, "Parameter NVS init failed: %s", esp_err_to_name(nvs_error));
        stop();
        return nvs_error;
    }

    const esp_err_t i2c_error = i2c_bus_.init(true);
    if (i2c_error != ESP_OK) {
        ESP_LOGE(kTag, "I2C bus init failed: %s", esp_err_to_name(i2c_error));
        stop();
        return i2c_error;
    }

    platform_ready_ = true;

    // Mark the driver for teardown before init: a partial init failure can
    // still have registered GPIO/ISR resources that deinit must release.
    imu_initialized_ = true;
    const auto imu_init = imu_driver_.init();
    if (imu_init != drivers::mpu6050::MPU6050::Status::Ok) {
        ESP_LOGE(kTag, "MPU6050 initialization failed");
        stop();
        return ESP_FAIL;
    }

    using middleware::work_queue::WorkQueueStatus;
    if (imu_work_item_.start() != WorkQueueStatus::Ok) {
        ESP_LOGE(kTag, "MPU6050 WorkItem startup failed");
        stop();
        return ESP_FAIL;
    }

    const auto barometer_start = barometer_work_item_.start();
    if (barometer_start != decltype(barometer_start)::Ok) {
        ESP_LOGE(kTag, "MS5611 WorkItem startup failed");
        stop();
        return ESP_FAIL;
    }

    const auto range_start = range_work_item_.start();
    if (range_start != decltype(range_start)::Ok) {
        ESP_LOGE(kTag, "VL53L0X WorkItem startup failed");
        stop();
        return ESP_FAIL;
    }

    const auto hygrometer_start = hygrometer_work_item_.start();
    if (hygrometer_start != decltype(hygrometer_start)::Ok) {
        ESP_LOGE(kTag, "SHT30 WorkItem startup failed");
        stop();
        return ESP_FAIL;
    }

    if (sensor_health_work_item_.start() != WorkQueueStatus::Ok) {
        ESP_LOGE(kTag, "Sensor health WorkItem startup failed");
        stop();
        return ESP_FAIL;
    }

    sensors_started_ = true;
    ESP_LOGI(
        kTag,
        "Sensor drivers started. IMU calibration and barometer ground reference are not provisioned; derived flight estimates remain invalid and Arm is inhibited.");
    return ESP_OK;
}

platform::hrt_abstime AppRuntime::clock_now(void*) noexcept
{
    return platform::hrt_absolute_time();
}

void AppRuntime::stop_sensor_workers() noexcept
{
    // All WorkQueue runners must be quiesced before touching a driver that
    // may be used from its worker. MPU6050 specifically requires this order
    // before disabling its data-ready interrupt and unregistering the ISR.
    if (imu_initialized_) {
        (void)imu_driver_.deinit();
        imu_initialized_ = false;
    }

    (void)sensor_health_work_item_.stop();
    (void)hygrometer_work_item_.stop();
    (void)range_work_item_.stop();
    (void)barometer_work_item_.stop();
    (void)imu_work_item_.stop();
    sensors_started_ = false;
}

void AppRuntime::stop() noexcept
{
    if (!started_ && started_runner_count_ == 0U) {
        return;
    }

    // Stop periodic LED work first, then join every queue task so no worker
    // can still access drivers or topics during teardown.
    (void)status_led_work_item_.stop();
    stop_started_runners();
    stop_sensor_workers();
    started_ = false;
    platform_ready_ = false;
}

} // namespace shahbaz::app
