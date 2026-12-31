/**
 * @file AppRuntime.cpp
 * @brief Ordered platform bring-up and WorkQueue lifecycle.
 */
#include "AppRuntime.hpp"

#include <cstdint>

#include "esp_log.h"
#include "esp_psram.h"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::app {
namespace {
constexpr char kTag[] = "ShahbazBoot";
constexpr std::uint32_t kQueueStackBytes = 4096U;
constexpr std::uint32_t kQueuePriority = 10U;
constexpr std::uint32_t kStartupTimeoutUs = 1000000U;
constexpr std::int8_t kSystemCoreId = 0;
constexpr std::int8_t kRateControlCoreId = 1;
} // namespace

AppRuntime::AppRuntime() noexcept
    : i2c_queue_(i2c_queue_mutex_, &i2c_isr_critical_),
      estimator_queue_(estimator_queue_mutex_),
      rate_queue_(rate_queue_mutex_),
      flight_queue_(flight_queue_mutex_),
      comms_queue_(comms_queue_mutex_),
      system_queue_(system_queue_mutex_),
      i2c_runner_(i2c_queue_, rtos_, {
          "wq_i2c0", kQueueStackBytes, kQueuePriority, kSystemCoreId, kStartupTimeoutUs}),
      estimator_runner_(estimator_queue_, rtos_, {
          "wq_estimator", kQueueStackBytes, kQueuePriority, kSystemCoreId, kStartupTimeoutUs}),
      rate_runner_(rate_queue_, rtos_, {
          "wq_rate", kQueueStackBytes, kQueuePriority, kRateControlCoreId, kStartupTimeoutUs}),
      flight_runner_(flight_queue_, rtos_, {
          "wq_flight", kQueueStackBytes, kQueuePriority, kSystemCoreId, kStartupTimeoutUs}),
      comms_runner_(comms_queue_, rtos_, {
          "wq_comms", 6144U, kQueuePriority, kSystemCoreId, kStartupTimeoutUs}),
      system_runner_(system_queue_, rtos_, {
          "wq_system", kQueueStackBytes, kQueuePriority, kSystemCoreId, kStartupTimeoutUs}),
      imu_driver_(i2c_bus_, &gpio_, 12U, drivers::mpu6050::MPU6050::kDefaultAddress,
                   &i2c_isr_critical_),
      barometer_driver_(i2c_bus_),
      // GPIO13/XSHUT remains disconnected until the physical breakout wiring is verified.
      range_driver_(i2c_bus_, nullptr),
      hygrometer_driver_(i2c_bus_),
      status_leds_(gpio_),
      topics_(topic_data_mutex_, topic_callback_mutex_),
      pwm_output_(pwm_timer_, topics_.actuator_output_status, {}),
      pwm_output_work_item_(
          rate_queue_, pwm_output_, topics_, pwm_output_mutex_, &clock_now, nullptr),
      wifi_topic_bridge_(
          topics_, &AppRuntime::queue_wifi_peer_telemetry, this),
      dtls_server_(wifi_link_),
      wifi_telemetry_work_item_(
          comms_queue_, &clock_now, nullptr, wifi_telemetry_mutex_, topics_,
          &AppRuntime::queue_wifi_telemetry, this),
      sensor_ingress_(topics_),
      parameter_registry_(
          parameter_storage_, topics_.parameter_update, parameter_state_mutex_,
          parameter_update_mutex_, &clock_now, nullptr, 1U),
      manual_control_work_item_(
          flight_queue_, &clock_now, nullptr, topics_.manual_control_input,
          topics_.link_status, topics_.manual_control_setpoint),
      ekf_module_(
          estimator_queue_, &clock_now, nullptr, topics_.sensor_combined,
          topics_.vehicle_air_data, topics_.distance_sensor,
          topics_.vehicle_land_detected, topics_.vehicle_attitude,
          topics_.vehicle_local_position),
      land_detector_module_(
          flight_queue_, &clock_now, nullptr, topics_.sensor_combined,
          topics_.vehicle_local_position, topics_.control_allocator_status,
          topics_.distance_sensor, topics_.vehicle_land_detected),
      commander_module_(
          flight_queue_, &clock_now, nullptr, topics_.sensor_combined,
          topics_.vehicle_air_data, topics_.distance_sensor,
          topics_.vehicle_attitude, topics_.vehicle_local_position,
          topics_.link_status, topics_.vehicle_land_detected,
          topics_.manual_control_setpoint, topics_.vehicle_command,
          topics_.actuator_output_status, topics_.vehicle_status,
          topics_.actuator_armed, topics_.led_control, topics_.failsafe_flags),
      flight_mode_manager_module_(
          flight_queue_, &clock_now, nullptr, topics_.manual_control_setpoint,
          topics_.vehicle_local_position, topics_.vehicle_attitude,
          topics_.vehicle_land_detected, topics_.link_status,
          topics_.vehicle_status, topics_.vehicle_command,
          topics_.trajectory_setpoint, flight_mode_config_),
      vehicle_control_mode_work_item_(
          flight_queue_, &clock_now, nullptr, flight_mode_manager_module_,
          topics_.vehicle_status, topics_.actuator_armed,
          topics_.trajectory_setpoint, topics_.link_status,
          topics_.vehicle_control_mode),
      position_control_module_(
          flight_queue_, &clock_now, nullptr, topics_.vehicle_local_position,
          topics_.trajectory_setpoint, topics_.actuator_armed,
          topics_.vehicle_land_detected, topics_.vehicle_control_mode,
          topics_.control_allocator_status, topics_.failsafe_flags,
          topics_.vehicle_attitude_setpoint, topics_.vehicle_thrust_setpoint),
      attitude_control_module_(
          rate_queue_, &clock_now, nullptr, topics_.vehicle_attitude,
          topics_.vehicle_attitude_setpoint, topics_.actuator_armed,
          topics_.vehicle_control_mode, topics_.vehicle_rates_setpoint),
      rate_control_module_(
          rate_queue_, &clock_now, nullptr, topics_.sensor_combined,
          topics_.vehicle_rates_setpoint, topics_.control_allocator_status,
          topics_.vehicle_land_detected, topics_.actuator_armed,
          topics_.vehicle_control_mode, topics_.vehicle_torque_setpoint,
          rate_control_config_, rate_metrics_critical_,
          &AppRuntime::report_control_failure, this),
      control_allocator_work_item_(
          rate_queue_, &clock_now, nullptr, topics_.vehicle_torque_setpoint,
          topics_.vehicle_thrust_setpoint, topics_.actuator_armed,
          topics_.actuator_motors, topics_.control_allocator_status,
          allocator_config_),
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

void AppRuntime::report_runtime_metrics() noexcept
{
    if (!started_) {
        ESP_LOGW(kTag, "Runtime metrics unavailable before application startup");
        return;
    }

    const auto rate_timing = rate_control_module_.timing_snapshot();
    ESP_LOGI(kTag,
             "Rate loop: nominal=%u us samples=%u period_valid=%u last_period=%u us "
             "last_exec=%u us max_jitter=%u us max_exec=%u us overruns=%u "
             "(period=%u exec=%u) clock_errors=%u",
             static_cast<unsigned>(rate_timing.nominal_period_us),
             static_cast<unsigned>(rate_timing.sample_count),
             static_cast<unsigned>(rate_timing.period_valid ? 1U : 0U),
             static_cast<unsigned>(rate_timing.last_period_us),
             static_cast<unsigned>(rate_timing.last_execution_us),
             static_cast<unsigned>(rate_timing.max_jitter_us),
             static_cast<unsigned>(rate_timing.max_execution_us),
             static_cast<unsigned>(rate_timing.overrun_count),
             static_cast<unsigned>(rate_timing.period_overrun_count),
             static_cast<unsigned>(rate_timing.execution_overrun_count),
             static_cast<unsigned>(rate_timing.clock_error_count));

    ESP_LOGI(kTag, "I2C device errors: mpu6050=%u ms5611=%u vl53l0x=%u sht30=%u",
             static_cast<unsigned>(imu_driver_.error_count()),
             static_cast<unsigned>(barometer_driver_.error_count()),
             static_cast<unsigned>(range_driver_.error_count()),
             static_cast<unsigned>(hygrometer_driver_.error_count()));

    CpuLoadSample cpu{};
    if (!runtime_metrics_.capture(cpu)) {
        ESP_LOGW(kTag, "FreeRTOS runtime snapshot unavailable (task capacity or idle task missing)");
        return;
    }

    if (cpu.valid) {
        ESP_LOGI(kTag, "CPU busy: core0=%u%% core1=%u%% sample=%llu us",
                 static_cast<unsigned>(cpu.core0_busy_percent),
                 static_cast<unsigned>(cpu.core1_busy_percent),
                 static_cast<unsigned long long>(cpu.interval_us));
    } else {
        ESP_LOGI(kTag, "CPU runtime baseline captured; next sample will report per-core load");
    }

    for (std::size_t i = 0U; i < runtime_metrics_.task_count(); ++i) {
        const TaskStatus_t& task = runtime_metrics_.task(static_cast<UBaseType_t>(i));
        ESP_LOGI(kTag, "Task %s stack minimum-free=%u bytes",
                 task.pcTaskName != nullptr ? task.pcTaskName : "unknown",
                 static_cast<unsigned>(task.usStackHighWaterMark));
    }

    for (const auto* const runner : runners_) {
        if (runner == nullptr || !runner->running()) {
            continue;
        }
        const std::uint32_t free_bytes = runner->stack_high_water_mark_bytes();
        const std::uint32_t capacity_bytes = runner->stack_capacity_bytes();
        const std::uint32_t margin_percent = runner->stack_margin_percent();
        ESP_LOGI(kTag, "WorkQueue %s stack minimum-free=%u/%u bytes (%u%%)",
                 runner->name(),
                 static_cast<unsigned>(free_bytes),
                 static_cast<unsigned>(capacity_bytes),
                 static_cast<unsigned>(margin_percent));
        if (margin_percent < 25U) {
            ESP_LOGE(kTag, "WorkQueue %s stack margin is below the 25%% target",
                     runner->name());
        }
    }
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

bool AppRuntime::stop_started_runners() noexcept
{
    while (started_runner_count_ > 0U) {
        const std::size_t index = started_runner_count_ - 1U;
        const platform::RtosStatus status =
            runners_[index]->stop(kStartupTimeoutUs);
        if (status != platform::RtosStatus::Ok) {
            ESP_LOGE(kTag, "WorkQueue runner %s did not stop cleanly: %u",
                     runners_[index]->name(),
                     static_cast<unsigned>(status));
            // Keep the failed runner in the rollback count. Sensor drivers
            // must not be deinitialized while this task could still use them.
            return false;
        }
        --started_runner_count_;
    }
    return true;
}

esp_err_t AppRuntime::start() noexcept
{
    if (started_ || started_runner_count_ != 0U) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!topic_data_mutex_.valid() || !topic_callback_mutex_.valid() ||
        !parameter_state_mutex_.valid() || !parameter_update_mutex_.valid() ||
        !i2c_queue_mutex_.valid() || !estimator_queue_mutex_.valid() ||
        !rate_queue_mutex_.valid() || !flight_queue_mutex_.valid() ||
        !comms_queue_mutex_.valid() || !system_queue_mutex_.valid() ||
        !wifi_telemetry_mutex_.valid() || !pwm_output_mutex_.valid()) {
        return ESP_ERR_NO_MEM;
    }

    if (status_leds_.init() != platform::GpioStatus::Ok) {
        return ESP_FAIL;
    }

    if (!register_queues()) {
        return ESP_ERR_INVALID_STATE;
    }

    for (esp32s3::EspWorkQueueRunner* const runner : runners_) {
        // Count the attempt before start(): a startup timeout can leave a
        // task handle that still needs an explicit join during rollback.
        ++started_runner_count_;
        const platform::RtosStatus status = runner->start();
        if (status != platform::RtosStatus::Ok) {
            (void)stop_started_runners();
            return ESP_FAIL;
        }
    }

    if (status_led_work_item_.start() !=
        middleware::work_queue::WorkQueueStatus::Ok) {
        (void)status_led_work_item_.stop();
        (void)stop_started_runners();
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

    const esp_err_t parameter_error = load_parameters();
    if (parameter_error != ESP_OK) {
        ESP_LOGE(kTag, "Parameter definition/load failed: %s",
                 esp_err_to_name(parameter_error));
        stop();
        return parameter_error;
    }

    // Do not add the ESP32-S3's weak internal pull-ups on top of unknown module pull-ups.
    // T8.2 must measure the effective bus resistance/rise-time before selecting pull-up policy.
    const esp_err_t i2c_error = i2c_bus_.init(false);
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
    if (imu_init != drivers::mpu6050::Status::Ok) {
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

    const auto start_module = [this](const char* const name,
                                     const middleware::work_queue::WorkQueueStatus status,
                                     bool& started) noexcept -> bool {
        if (status != middleware::work_queue::WorkQueueStatus::Ok) {
            ESP_LOGE(kTag, "%s startup failed", name);
            return false;
        }
        started = true;
        return true;
    };

    using middleware::work_queue::WorkQueueStatus;
    if (!start_module("manual control", manual_control_work_item_.start(),
                      manual_control_started_) ||
        !start_module("EKF", ekf_module_.start(), ekf_started_) ||
        !start_module("land detector", land_detector_module_.start(),
                      land_detector_started_) ||
        !start_module("Commander", commander_module_.start(), commander_started_) ||
        !start_module("flight mode manager", flight_mode_manager_module_.start(),
                      flight_mode_manager_started_) ||
        !start_module("vehicle control mode", vehicle_control_mode_work_item_.start(),
                      vehicle_control_mode_started_) ||
        !start_module("position control", position_control_module_.start(),
                      position_control_started_) ||
        !start_module("attitude control", attitude_control_module_.start(),
                      attitude_control_started_) ||
        !start_module("rate control", rate_control_module_.start(),
                      rate_control_started_) ||
        !start_module("control allocator", control_allocator_work_item_.start(),
                      control_allocator_started_)) {
        stop();
        return ESP_FAIL;
    }

    ESP_LOGI(
        kTag,
        "Sensor ingress, EKF, land detector, manual-control gate, Commander and control modules started. Sensor calibration and barometer ground reference are not provisioned; derived estimates remain invalid and Arm is inhibited. Wi-Fi/DTLS and PWM/ESC output remain disabled pending secure provisioning and hardware acceptance.");
    return ESP_OK;
}

esp_err_t AppRuntime::load_parameters() noexcept
{
    using middleware::parameters::ParamStatus;

    if (!parameters_defined_) {
        if (parameter_registry_.define_float(
                "MAN_DEAD", 0.05F, 0.0F, 0.35F,
                manual_deadzone_parameter_) != ParamStatus::Ok ||
            parameter_registry_.define_float(
                "MAN_EXPO", 0.3F, 0.0F, 1.0F,
                manual_expo_parameter_) != ParamStatus::Ok ||
            parameter_registry_.define_float(
                "MAN_SLEW", 4.0F, 0.5F, 8.0F,
                manual_slew_parameter_) != ParamStatus::Ok) {
            return ESP_ERR_INVALID_STATE;
        }
        parameters_defined_ = true;
    }

    parameter_storage_.set_armed(false);
    const ParamStatus load_status = parameter_registry_.load_all();
    if (load_status == ParamStatus::VersionMismatch) {
        // First boot or a schema change: defaults have been applied atomically.
        // Persist that known baseline so a later boot can detect schema drift.
        if (parameter_registry_.save_all(false) != ParamStatus::Ok) {
            return ESP_FAIL;
        }
    } else if (load_status != ParamStatus::Ok) {
        return ESP_FAIL;
    }

    modules::manual_control::Config manual_config{};
    if (manual_deadzone_parameter_.get(manual_config.deadzone) != ParamStatus::Ok ||
        manual_expo_parameter_.get(manual_config.expo) != ParamStatus::Ok ||
        manual_slew_parameter_.get(manual_config.slew_per_s) != ParamStatus::Ok ||
        !manual_control_work_item_.configure(manual_config)) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(kTag, "Loaded NVS parameters: manual deadzone=%.3f expo=%.3f slew=%.2f/s",
             static_cast<double>(manual_config.deadzone),
             static_cast<double>(manual_config.expo),
             static_cast<double>(manual_config.slew_per_s));
    return ESP_OK;
}

void AppRuntime::report_control_failure(
    void* const context,
    const bool failed,
    const std::uint64_t now_us) noexcept
{
    auto* const runtime = static_cast<AppRuntime*>(context);
    if (runtime == nullptr) {
        return;
    }
    if (failed && runtime->control_fault_count_ != UINT32_MAX) {
        ++runtime->control_fault_count_;
    }

    msg::ActuatorOutputStatus event{};
    event.timestamp = now_us;
    event.timestamp_sample = now_us;
    event.fault = failed
        ? msg::ActuatorOutputFault::InvalidCommand
        : msg::ActuatorOutputFault::None;
    event.error_count = runtime->control_fault_count_;
    event.valid = now_us != 0U;
    (void)runtime->topics_.actuator_output_status.publish(event);
}

platform::hrt_abstime AppRuntime::clock_now(void*) noexcept
{
    return platform::hrt_absolute_time();
}

void AppRuntime::stop_modules() noexcept
{
    if (control_allocator_started_) {
        (void)control_allocator_work_item_.stop();
        control_allocator_started_ = false;
    }
    if (rate_control_started_) {
        (void)rate_control_module_.stop();
        rate_control_started_ = false;
    }
    if (attitude_control_started_) {
        (void)attitude_control_module_.stop();
        attitude_control_started_ = false;
    }
    if (position_control_started_) {
        (void)position_control_module_.stop();
        position_control_started_ = false;
    }
    if (vehicle_control_mode_started_) {
        (void)vehicle_control_mode_work_item_.stop();
        vehicle_control_mode_started_ = false;
    }
    if (flight_mode_manager_started_) {
        (void)flight_mode_manager_module_.stop();
        flight_mode_manager_started_ = false;
    }
    if (commander_started_) {
        (void)commander_module_.stop();
        commander_started_ = false;
    }
    if (land_detector_started_) {
        (void)land_detector_module_.stop();
        land_detector_started_ = false;
    }
    if (ekf_started_) {
        (void)ekf_module_.stop();
        ekf_started_ = false;
    }
    if (manual_control_started_) {
        (void)manual_control_work_item_.stop();
        manual_control_started_ = false;
    }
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
    const esp_err_t pwm_status = stop_pwm_output();
    if (pwm_status != ESP_OK) {
        ESP_LOGE(kTag, "PWM output did not shut down cleanly: %s",
                 esp_err_to_name(pwm_status));
        return;
    }
    const esp_err_t wifi_status = stop_wifi_transport();
    if (wifi_status != ESP_OK) {
        ESP_LOGE(kTag, "Wi-Fi/DTLS transport did not stop cleanly: %s",
                 esp_err_to_name(wifi_status));
        return;
    }
    if (!started_ && started_runner_count_ == 0U) {
        return;
    }

    // Stop producers first, then join every queue task before touching any
    // driver resource. A failed join leaves the runtime allocated and retryable.
    stop_modules();
    (void)status_led_work_item_.stop();
    if (!stop_started_runners()) {
        ESP_LOGE(kTag, "Rollback incomplete; sensor drivers remain initialized");
        return;
    }
    stop_sensor_workers();
    started_ = false;
    platform_ready_ = false;
}



esp_err_t AppRuntime::start_pwm_output(
    const drivers::pwm_out::Config& config,
    const std::uint64_t armed_state_max_age_us) noexcept
{
    if (!started_ || !platform_ready_ || !rate_runner_.running() ||
        !pwm_output_mutex_.valid() || pwm_output_.initialized() ||
        pwm_output_work_item_.active()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (armed_state_max_age_us == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    const auto config_status = pwm_output_.configure(config);
    if (config_status != drivers::pwm_out::Status::Ok) {
        return ESP_ERR_INVALID_ARG;
    }

    const auto init_status = pwm_output_.init();
    if (init_status != drivers::pwm_out::Status::Ok) {
        (void)pwm_output_.shutdown(clock_now(nullptr));
        return ESP_FAIL;
    }

    const auto work_status = pwm_output_work_item_.start(armed_state_max_age_us);
    if (work_status != PwmOutWorkItemStatus::Ok) {
        const auto shutdown_status = pwm_output_.shutdown(clock_now(nullptr));
        if (shutdown_status != drivers::pwm_out::Status::Ok) {
            ESP_LOGE(kTag, "PWM output rollback failed after WorkItem startup error");
        }
        return ESP_FAIL;
    }

    ESP_LOGW(kTag,
             "PWM output enabled with explicit ESC profile; physical motor/propeller safety gates remain the operator's responsibility");
    return ESP_OK;
}

esp_err_t AppRuntime::stop_pwm_output() noexcept
{
    if (!pwm_output_mutex_.valid()) {
        return pwm_output_.initialized() ? ESP_FAIL : ESP_OK;
    }

    const auto status = pwm_output_work_item_.stop();
    if (status == PwmOutWorkItemStatus::Ok) {
        return ESP_OK;
    }
    ESP_LOGE(kTag, "PWM output shutdown failed (status=%u)",
             static_cast<unsigned>(status));
    return ESP_FAIL;
}

esp_err_t AppRuntime::start_wifi_transport(
    const platform::WifiCredentialsView& credentials,
    const std::uint16_t udp_port) noexcept
{
    if (!started_ || !platform_ready_ || !comms_runner_.running() ||
        !wifi_telemetry_mutex_.valid() || dtls_server_.running()) {
        return ESP_ERR_INVALID_STATE;
    }

    const platform::esp32s3::DtlsServerCallbacks callbacks{
        &wifi_topic_bridge_,
        &WifiLinkTopicBridge::publish_manual_control,
        &WifiLinkTopicBridge::publish_vehicle_command,
        &WifiLinkTopicBridge::publish_link_status
    };
    const esp_err_t server_status =
        dtls_server_.start(credentials, callbacks, udp_port);
    if (server_status != ESP_OK) {
        return server_status;
    }

    const auto telemetry_status = wifi_telemetry_work_item_.start();
    if (telemetry_status != middleware::work_queue::WorkQueueStatus::Ok) {
        const esp_err_t stop_status = dtls_server_.stop();
        if (stop_status != ESP_OK) {
            ESP_LOGE(kTag, "DTLS rollback failed after telemetry startup error: %s",
                     esp_err_to_name(stop_status));
            return stop_status;
        }
        return ESP_FAIL;
    }

    ESP_LOGI(kTag, "Provisioned WPA2/DTLS transport started on UDP port %u",
             static_cast<unsigned>(udp_port));
    return ESP_OK;
}

esp_err_t AppRuntime::stop_wifi_transport() noexcept
{
    if (!wifi_telemetry_mutex_.valid()) {
        return ESP_OK;
    }
    const auto telemetry_status = wifi_telemetry_work_item_.stop();
    if (telemetry_status != middleware::work_queue::WorkQueueStatus::Ok) {
        return ESP_FAIL;
    }
    return dtls_server_.stop();
}

bool AppRuntime::queue_wifi_telemetry(
    void* context, const mavlink_message_t& message) noexcept
{
    auto* const runtime = static_cast<AppRuntime*>(context);
    return runtime != nullptr &&
        runtime->dtls_server_.broadcast_telemetry(message);
}

bool AppRuntime::queue_wifi_peer_telemetry(
    void* context, const std::uint32_t peer_id,
    const mavlink_message_t& message) noexcept
{
    auto* const runtime = static_cast<AppRuntime*>(context);
    return runtime != nullptr &&
        runtime->dtls_server_.send_telemetry_to_peer(peer_id, message);
}

} // namespace shahbaz::app
