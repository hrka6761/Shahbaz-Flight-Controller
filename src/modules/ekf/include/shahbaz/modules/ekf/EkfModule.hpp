/**
 * @file EkfModule.hpp
 * @brief Reactive uORB/WorkQueue adapter for the vertical error-state EKF.
 */
#pragma once

#include <cstdint>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/ekf/EkfEstimator.hpp"

namespace shahbaz::modules::ekf {

/**
 * @brief Runs the estimator on the supplied estimator work queue.
 *
 * Subscribe to SensorCombined, VehicleAirData, DistanceSensor and
 * VehicleLandDetected. Every callback only schedules this work item; the
 * estimator reads coherent latest snapshots and processes only a new IMU
 * sample. Both output topics are published on each IMU update, including
 * invalid outputs, so consumers cannot accidentally retain stale validity.
 *
 * The owner must supply the queue registered as WorkQueueId::Estimator and
 * must keep all referenced topics, queue and clock context alive longer than
 * this module. Call start() after construction and stop()/destroy only after
 * the sensor producers have been quiesced.
 */
class EkfModule final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    EkfModule(
        middleware::work_queue::WorkQueue& estimator_queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::SensorCombined>& imu_topic,
        middleware::uorb::Topic<msg::VehicleAirData>& barometer_topic,
        middleware::uorb::Topic<msg::DistanceSensor>& range_topic,
        middleware::uorb::Topic<msg::VehicleLandDetected>& land_topic,
        middleware::uorb::Topic<msg::VehicleAttitude>& attitude_topic,
        middleware::uorb::Topic<msg::VehicleLocalPosition>& local_position_topic,
        const EkfEstimatorConfig& config = {}) noexcept
        : WorkItem(estimator_queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          imu_subscription_(imu_topic),
          barometer_subscription_(barometer_topic),
          range_subscription_(range_topic),
          land_subscription_(land_topic),
          imu_callback_(imu_topic, *this),
          barometer_callback_(barometer_topic, *this),
          range_callback_(range_topic, *this),
          land_callback_(land_topic, *this),
          attitude_topic_(attitude_topic),
          local_position_topic_(local_position_topic),
          estimator_(config)
    {
    }

    EkfModule(const EkfModule&) = delete;
    EkfModule& operator=(const EkfModule&) = delete;

    ~EkfModule() override { (void)ScheduleClear(); }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr &&
               imu_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               barometer_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               range_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               land_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               estimator_.valid_config();
    }

    /** @brief Queue one initial pass to consume topics published before subscription. */
    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        if (!ready()) {
            return middleware::work_queue::WorkQueueStatus::InvalidArgument;
        }
        return ScheduleNow();
    }

    /** @brief Clear pending work before stopping sensor producers or destroying the module. */
    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        return ScheduleClear();
    }

    [[nodiscard]] bool last_update_valid() const noexcept
    {
        return last_update_valid_;
    }

    void Run() noexcept override
    {
        bool new_imu = false;
        msg::SensorCombined next_imu{};
        if (imu_subscription_.update(next_imu)) {
            imu_sample_ = next_imu;
            new_imu = true;
        }

        msg::VehicleAirData next_barometer{};
        if (barometer_subscription_.update(next_barometer)) {
            barometer_sample_ = next_barometer;
        }

        msg::DistanceSensor next_range{};
        if (range_subscription_.update(next_range)) {
            range_sample_ = next_range;
        }

        msg::VehicleLandDetected next_land{};
        if (land_subscription_.update(next_land)) {
            land_sample_ = next_land;
        }

        // Aiding callbacks never run an EKF epoch without a new IMU sample.
        if (!new_imu || clock_now_ == nullptr) {
            return;
        }

        msg::VehicleAttitude attitude{};
        msg::VehicleLocalPosition local_position{};
        last_update_valid_ = estimator_.process(
            imu_sample_,
            barometer_sample_,
            range_sample_,
            land_sample_,
            clock_now_(clock_context_),
            attitude,
            local_position);

        // Publish invalid snapshots as well as valid ones to clear consumer
        // validity immediately when an input times out or the IMU is rejected.
        (void)attitude_topic_.publish(attitude);
        (void)local_position_topic_.publish(local_position);
    }

private:
    ClockNow clock_now_{nullptr};
    void* clock_context_{nullptr};

    middleware::uorb::Subscription<msg::SensorCombined> imu_subscription_;
    middleware::uorb::Subscription<msg::VehicleAirData> barometer_subscription_;
    middleware::uorb::Subscription<msg::DistanceSensor> range_subscription_;
    middleware::uorb::Subscription<msg::VehicleLandDetected> land_subscription_;

    middleware::uorb::SubscriptionCallbackWorkItem<msg::SensorCombined,
        middleware::work_queue::WorkItem> imu_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleAirData,
        middleware::work_queue::WorkItem> barometer_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::DistanceSensor,
        middleware::work_queue::WorkItem> range_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLandDetected,
        middleware::work_queue::WorkItem> land_callback_;

    middleware::uorb::Topic<msg::VehicleAttitude>& attitude_topic_;
    middleware::uorb::Topic<msg::VehicleLocalPosition>& local_position_topic_;
    EkfEstimator estimator_{};

    msg::SensorCombined imu_sample_{};
    msg::VehicleAirData barometer_sample_{};
    msg::DistanceSensor range_sample_{};
    msg::VehicleLandDetected land_sample_{};
    bool last_update_valid_{false};
};

} // namespace shahbaz::modules::ekf
