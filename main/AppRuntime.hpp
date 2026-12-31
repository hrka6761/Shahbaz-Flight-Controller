/**
 * @file AppRuntime.hpp
 * @brief Static-lifetime ESP32-S3 application infrastructure and safe boot gates.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "EspGpio.hpp"
#include "EspI2cBus.hpp"
#include "EspNvsStorage.hpp"
#include "EspPwmTimer.hpp"
#include "EspRtos.hpp"
#include "EspWorkQueueRunner.hpp"
#include "DtlsServer.hpp"
#include "WifiTelemetryWorkItem.hpp"
#include "PwmOutWorkItem.hpp"
#include "shahbaz/drivers/pwm_out/PwmOut.hpp"
#include "WifiLinkTopicBridge.hpp"
#include "FlightTopics.hpp"
#include "StatusLedWorkItem.hpp"
#include "ControlAllocatorWorkItem.hpp"
#include "ManualControlWorkItem.hpp"
#include "VehicleControlModeWorkItem.hpp"
#include "RuntimeMetrics.hpp"
#include "shahbaz/middleware/parameters/ParameterRegistry.hpp"
#include "shahbaz/modules/commander/CommanderModule.hpp"
#include "shahbaz/modules/ekf/EkfModule.hpp"
#include "shahbaz/modules/flight_mode_manager/FlightModeManagerModule.hpp"
#include "shahbaz/modules/land_detector/LandDetectorModule.hpp"
#include "shahbaz/modules/mc_att_control/AttitudeControlModule.hpp"
#include "shahbaz/modules/mc_pos_control/PositionControlModule.hpp"
#include "shahbaz/modules/mc_rate_control/RateControlModule.hpp"
#include "shahbaz/modules/wifi_link/WifiLink.hpp"
#include "SensorIngress.hpp"
#include "SensorHealthWorkItem.hpp"
#include "shahbaz/drivers/mpu6050/MPU6050.hpp"
#include "shahbaz/drivers/mpu6050/MPU6050WorkItem.hpp"
#include "shahbaz/drivers/ms5611/MS5611.hpp"
#include "shahbaz/drivers/ms5611/MS5611WorkItem.hpp"
#include "shahbaz/drivers/vl53l0x/VL53L0X.hpp"
#include "shahbaz/drivers/vl53l0x/VL53L0XWorkItem.hpp"
#include "shahbaz/drivers/sht30/SHT30.hpp"
#include "shahbaz/drivers/sht30/SHT30WorkItem.hpp"
#include "shahbaz/drivers/lights/StatusLeds.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"

#include "esp_err.h"

namespace shahbaz::app {

class AppRuntime final {
public:
    AppRuntime() noexcept;
    ~AppRuntime();

    AppRuntime(const AppRuntime&) = delete;
    AppRuntime& operator=(const AppRuntime&) = delete;

    [[nodiscard]] esp_err_t start() noexcept;
    void stop() noexcept;
    void report_runtime_metrics() noexcept;
    /** Start SoftAP/DTLS only with credentials supplied by the secure provisioner. */
    [[nodiscard]] esp_err_t start_wifi_transport(
        const platform::WifiCredentialsView& credentials,
        std::uint16_t udp_port = 14550U) noexcept;
    [[nodiscard]] esp_err_t stop_wifi_transport() noexcept;
    /** Start PWM only with a physically measured and approved ESC profile. */
    [[nodiscard]] esp_err_t start_pwm_output(
        const drivers::pwm_out::Config& config,
        std::uint64_t armed_state_max_age_us) noexcept;
    [[nodiscard]] esp_err_t stop_pwm_output() noexcept;

    [[nodiscard]] bool started() const noexcept { return started_; }
    [[nodiscard]] bool platform_ready() const noexcept { return platform_ready_; }
    [[nodiscard]] bool sensors_started() const noexcept { return sensors_started_; }
    [[nodiscard]] FlightTopics& topics() noexcept { return topics_; }
    [[nodiscard]] middleware::work_queue::WorkQueueManager& queues() noexcept
    {
        return queue_manager_;
    }

private:
    static platform::hrt_abstime clock_now(void*) noexcept;
    [[nodiscard]] bool register_queues() noexcept;
    void stop_sensor_workers() noexcept;
    void stop_modules() noexcept;
    static void report_control_failure(void* context, bool failed, std::uint64_t now_us) noexcept;
    static bool queue_wifi_telemetry(
        void* context, const mavlink_message_t& message) noexcept;
    static bool queue_wifi_peer_telemetry(
        void* context, std::uint32_t peer_id,
        const mavlink_message_t& message) noexcept;
    [[nodiscard]] esp_err_t load_parameters() noexcept;
    [[nodiscard]] bool stop_started_runners() noexcept;

    esp32s3::EspRtos rtos_{};

    esp32s3::EspMutex topic_data_mutex_{};
    esp32s3::EspMutex topic_callback_mutex_{};
    esp32s3::EspMutex parameter_state_mutex_{};
    esp32s3::EspMutex parameter_update_mutex_{};

    esp32s3::EspMutex i2c_queue_mutex_{};
    esp32s3::EspMutex estimator_queue_mutex_{};
    esp32s3::EspMutex rate_queue_mutex_{};
    esp32s3::EspMutex flight_queue_mutex_{};
    esp32s3::EspMutex comms_queue_mutex_{};
    esp32s3::EspMutex wifi_telemetry_mutex_{};
    esp32s3::EspMutex pwm_output_mutex_{};
    esp32s3::EspMutex system_queue_mutex_{};
    esp32s3::EspIsrCriticalSection i2c_isr_critical_{};
    esp32s3::EspIsrCriticalSection rate_metrics_critical_{};

    middleware::work_queue::WorkQueue i2c_queue_;
    middleware::work_queue::WorkQueue estimator_queue_;
    middleware::work_queue::WorkQueue rate_queue_;
    middleware::work_queue::WorkQueue flight_queue_;
    middleware::work_queue::WorkQueue comms_queue_;
    middleware::work_queue::WorkQueue system_queue_;

    middleware::work_queue::WorkQueueManager queue_manager_{};

    esp32s3::EspWorkQueueRunner i2c_runner_;
    esp32s3::EspWorkQueueRunner estimator_runner_;
    esp32s3::EspWorkQueueRunner rate_runner_;
    esp32s3::EspWorkQueueRunner flight_runner_;
    esp32s3::EspWorkQueueRunner comms_runner_;
    esp32s3::EspWorkQueueRunner system_runner_;

    esp32s3::EspI2cBus i2c_bus_{};
    esp32s3::EspGpio gpio_{};
    drivers::mpu6050::MPU6050 imu_driver_;
    drivers::ms5611::MS5611 barometer_driver_;
    drivers::vl53l0x::VL53L0X range_driver_;
    drivers::sht30::SHT30 hygrometer_driver_;
    esp32s3::EspNvsStorage parameter_storage_{};
    esp32s3::EspPwmTimer pwm_timer_{};
    drivers::lights::StatusLeds status_leds_;
    FlightTopics topics_;
    drivers::pwm_out::PwmOut pwm_output_;
    PwmOutWorkItem pwm_output_work_item_;
    WifiLinkTopicBridge wifi_topic_bridge_;
    modules::wifi_link::WifiLink wifi_link_{};
    platform::esp32s3::DtlsServer dtls_server_;
    WifiTelemetryWorkItem wifi_telemetry_work_item_;
    SensorIngress sensor_ingress_;
    middleware::parameters::ParameterRegistry<8U> parameter_registry_;
    middleware::parameters::ParamFloat manual_deadzone_parameter_{};
    middleware::parameters::ParamFloat manual_expo_parameter_{};
    middleware::parameters::ParamFloat manual_slew_parameter_{};
    RuntimeMetrics runtime_metrics_{};

    modules::flight_mode_manager::FlightModeManagerModuleConfig flight_mode_config_{};
    modules::mc_rate_control::RateControlModule::RuntimeConfig rate_control_config_{};
    ControlAllocatorWorkItemConfig allocator_config_{};

    ManualControlWorkItem manual_control_work_item_;
    modules::ekf::EkfModule ekf_module_;
    modules::land_detector::LandDetectorModule land_detector_module_;
    modules::commander::CommanderModule commander_module_;
    modules::flight_mode_manager::FlightModeManagerModule flight_mode_manager_module_;
    VehicleControlModeWorkItem vehicle_control_mode_work_item_;
    modules::mc_pos_control::PositionControlModule position_control_module_;
    modules::mc_att_control::AttitudeControlModule attitude_control_module_;
    modules::mc_rate_control::RateControlModule rate_control_module_;
    ControlAllocatorWorkItem control_allocator_work_item_;

    drivers::mpu6050::MPU6050WorkItem imu_work_item_;
    drivers::ms5611::MS5611WorkItem barometer_work_item_;
    drivers::vl53l0x::VL53L0XWorkItem range_work_item_;
    drivers::sht30::SHT30WorkItem hygrometer_work_item_;
    SensorHealthWorkItem sensor_health_work_item_;
    StatusLedWorkItem status_led_work_item_;

    std::array<esp32s3::EspWorkQueueRunner*, 6U> runners_{};
    std::size_t started_runner_count_{0U};
    bool queues_registered_{false};
    bool started_{false};
    bool platform_ready_{false};
    bool imu_initialized_{false};
    bool sensors_started_{false};
    bool parameters_defined_{false};
    bool manual_control_started_{false};
    bool ekf_started_{false};
    bool land_detector_started_{false};
    bool commander_started_{false};
    bool flight_mode_manager_started_{false};
    bool vehicle_control_mode_started_{false};
    bool position_control_started_{false};
    bool attitude_control_started_{false};
    bool rate_control_started_{false};
    bool control_allocator_started_{false};
    std::uint32_t control_fault_count_{0U};
};

} // namespace shahbaz::app
