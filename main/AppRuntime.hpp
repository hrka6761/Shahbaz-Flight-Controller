/**
 * @file AppRuntime.hpp
 * @brief Static-lifetime ESP32-S3 application infrastructure and safe boot gates.
 */
#pragma once

#include <array>
#include <cstddef>

#include "EspGpio.hpp"
#include "EspI2cBus.hpp"
#include "EspNvsStorage.hpp"
#include "EspPwmTimer.hpp"
#include "EspRtos.hpp"
#include "EspWorkQueueRunner.hpp"
#include "FlightTopics.hpp"
#include "StatusLedWorkItem.hpp"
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

    [[nodiscard]] bool started() const noexcept { return started_; }
    [[nodiscard]] bool platform_ready() const noexcept { return platform_ready_; }
    [[nodiscard]] FlightTopics& topics() noexcept { return topics_; }
    [[nodiscard]] middleware::work_queue::WorkQueueManager& queues() noexcept
    {
        return queue_manager_;
    }

private:
    [[nodiscard]] bool register_queues() noexcept;
    void stop_started_runners() noexcept;

    esp32s3::EspRtos rtos_{};

    esp32s3::EspMutex topic_data_mutex_{};
    esp32s3::EspMutex topic_callback_mutex_{};

    esp32s3::EspMutex i2c_queue_mutex_{};
    esp32s3::EspMutex estimator_queue_mutex_{};
    esp32s3::EspMutex rate_queue_mutex_{};
    esp32s3::EspMutex flight_queue_mutex_{};
    esp32s3::EspMutex comms_queue_mutex_{};
    esp32s3::EspMutex system_queue_mutex_{};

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
    esp32s3::EspNvsStorage parameter_storage_{};
    esp32s3::EspPwmTimer pwm_timer_{};
    drivers::lights::StatusLeds status_leds_;
    FlightTopics topics_;
    StatusLedWorkItem status_led_work_item_;

    std::array<esp32s3::EspWorkQueueRunner*, 6U> runners_{};
    std::size_t started_runner_count_{0U};
    bool queues_registered_{false};
    bool started_{false};
    bool platform_ready_{false};
};

} // namespace shahbaz::app
