/**
 * @file LandDetectorModule.hpp
 * @brief Reactive uORB/WorkQueue adapter for the multicopter land detector.
 */
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/land_detector/LandDetector.hpp"

namespace shahbaz::modules::land_detector {

struct LandDetectorModuleConfig final {
    Config detector{};
    std::uint64_t max_imu_age_us{20000U};
    std::uint64_t max_position_age_us{50000U};
    std::uint64_t max_thrust_age_us{50000U};
    std::uint64_t max_range_age_us{150000U};
    std::uint64_t max_core_source_skew_us{20000U};
    std::uint8_t minimum_range_quality{25U};
    std::uint64_t update_interval_us{5000U};

    [[nodiscard]] bool valid() const noexcept
    {
        return detector.valid() && max_imu_age_us > 0U &&
               max_position_age_us > 0U && max_thrust_age_us > 0U &&
               max_range_age_us > 0U && max_core_source_skew_us > 0U &&
               minimum_range_quality > 0U && minimum_range_quality <= 100U &&
               update_interval_us > 0U;
    }
};

/**
 * @brief Executes land detection on the supplied flight-control WorkQueue.
 *
 * Inputs are the EKF vertical state, the allocator's normalized mean
 * post-slew motor command (not physical thrust), calibrated IMU data and the
 * raw ToF message. The raw ToF timestamp/status/quality gates the EKF's
 * independent HAGL value; invalid or missing ToF selects the longer no-ToF
 * contact dwell. The output is informational only and never disarms.
 *
 * The owner must keep the queue, clock and topics alive for this object's
 * lifetime. Stop sensor publishers before destroying this module.
 */
class LandDetectorModule final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;

    LandDetectorModule(
        middleware::work_queue::WorkQueue& flight_control_queue,
        ClockNow clock_now,
        void* clock_context,
        middleware::uorb::Topic<msg::SensorCombined>& imu_topic,
        middleware::uorb::Topic<msg::VehicleLocalPosition>& position_topic,
        middleware::uorb::Topic<msg::ControlAllocatorStatus>& thrust_topic,
        middleware::uorb::Topic<msg::DistanceSensor>& range_topic,
        middleware::uorb::Topic<msg::VehicleLandDetected>& output_topic,
        const LandDetectorModuleConfig& config = {}) noexcept
        : WorkItem(flight_control_queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          imu_subscription_(imu_topic),
          position_subscription_(position_topic),
          thrust_subscription_(thrust_topic),
          range_subscription_(range_topic),
          imu_callback_(imu_topic, *this),
          position_callback_(position_topic, *this),
          thrust_callback_(thrust_topic, *this),
          range_callback_(range_topic, *this),
          output_topic_(output_topic),
          config_(config),
          detector_(config.detector)
    {
    }

    LandDetectorModule(const LandDetectorModule&) = delete;
    LandDetectorModule& operator=(const LandDetectorModule&) = delete;

    ~LandDetectorModule() override
    {
        active_.store(false, std::memory_order_release);
        (void)ScheduleClear();
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr && config_.valid() &&
               imu_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               position_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               thrust_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               range_callback_.status() == middleware::uorb::TopicStatus::Ok &&
               detector_.valid_config();
    }

    /** @brief Queue an initial snapshot after all subscriptions are installed. */
    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        if (!ready()) {
            return middleware::work_queue::WorkQueueStatus::InvalidArgument;
        }
        active_.store(true, std::memory_order_release);
        const auto status = ScheduleNow();
        if (status != middleware::work_queue::WorkQueueStatus::Ok) {
            active_.store(false, std::memory_order_release);
        }
        return status;
    }

    /** @brief Clear pending work after input publishers have been quiesced. */
    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        active_.store(false, std::memory_order_release);
        return ScheduleClear();
    }

    [[nodiscard]] bool last_update_valid() const noexcept
    {
        return last_update_valid_;
    }

    void Run() noexcept override
    {
        if (!active_.load(std::memory_order_acquire) || clock_now_ == nullptr) {
            return;
        }

        msg::SensorCombined next_imu{};
        if (imu_subscription_.update(next_imu)) {
            imu_sample_ = next_imu;
        }

        msg::VehicleLocalPosition next_position{};
        if (position_subscription_.update(next_position)) {
            position_sample_ = next_position;
        }

        msg::ControlAllocatorStatus next_thrust{};
        if (thrust_subscription_.update(next_thrust)) {
            thrust_sample_ = next_thrust;
        }

        msg::DistanceSensor next_range{};
        if (range_subscription_.update(next_range)) {
            range_sample_ = next_range;
        }

        const std::uint64_t now_us = clock_now_(clock_context_);
        const Input input = make_input(now_us);
        const msg::VehicleLandDetected output = detector_.update(input, now_us);
        last_update_valid_ = output.valid;

        // Publish invalid snapshots too, so a downstream consumer cannot
        // retain an old landed/freefall flag after an input timeout. The
        // periodic wake also expires state when every producer goes silent.
        (void)output_topic_.publish(output);

        if (active_.load(std::memory_order_acquire)) {
            (void)ScheduleDelayed(config_.update_interval_us);
        }
    }

    [[nodiscard]] static bool fresh(
        const std::uint64_t sample_us,
        const std::uint64_t now_us,
        const std::uint64_t maximum_age_us) noexcept
    {
        return now_us >= sample_us && now_us - sample_us <= maximum_age_us;
    }

    [[nodiscard]] static bool finite_vector(const float values[3U]) noexcept
    {
        return std::isfinite(values[0U]) &&
               std::isfinite(values[1U]) &&
               std::isfinite(values[2U]);
    }

    [[nodiscard]] Input make_input(const std::uint64_t now_us) const noexcept
    {
        Input input{};
        const bool imu_valid =
            imu_sample_.valid && (imu_sample_.valid_flags & 0x03U) == 0x03U &&
            fresh(imu_sample_.timestamp_sample, now_us, config_.max_imu_age_us) &&
            (imu_sample_.timestamp == 0U || now_us >= imu_sample_.timestamp) &&
            finite_vector(imu_sample_.gyro_rad) &&
            finite_vector(imu_sample_.accel_m_s2);

        const bool position_valid =
            position_sample_.valid && position_sample_.vz_valid &&
            std::isfinite(position_sample_.vz_m_s) &&
            fresh(position_sample_.timestamp_sample, now_us,
                  config_.max_position_age_us) &&
            (position_sample_.timestamp == 0U ||
             now_us >= position_sample_.timestamp);

        const bool thrust_valid =
            thrust_sample_.valid && std::isfinite(thrust_sample_.achieved_thrust) &&
            thrust_sample_.achieved_thrust >= 0.0F &&
            thrust_sample_.achieved_thrust <= 1.0F &&
            fresh(thrust_sample_.timestamp_sample, now_us,
                  config_.max_thrust_age_us) &&
            (thrust_sample_.timestamp == 0U ||
             now_us >= thrust_sample_.timestamp);

        const std::uint64_t latest_core_sample = std::max(
            imu_sample_.timestamp_sample,
            std::max(position_sample_.timestamp_sample,
                     thrust_sample_.timestamp_sample));
        const std::uint64_t earliest_core_sample = std::min(
            imu_sample_.timestamp_sample,
            std::min(position_sample_.timestamp_sample,
                     thrust_sample_.timestamp_sample));
        const bool core_samples_aligned =
            latest_core_sample >= earliest_core_sample &&
            latest_core_sample - earliest_core_sample <=
                config_.max_core_source_skew_us;

        input.timestamp_sample = latest_core_sample;
        // Include a newer ToF epoch so a newly invalid/low-quality return
        // restarts the contact dwell even when the core sources did not move.
        if (range_sample_.timestamp_sample <= now_us &&
            range_sample_.timestamp_sample > input.timestamp_sample) {
            input.timestamp_sample = range_sample_.timestamp_sample;
        }
        input.valid = imu_valid && position_valid && thrust_valid &&
                      core_samples_aligned;
        if (!input.valid) {
            return input;
        }

        const float gyro_x = imu_sample_.gyro_rad[0U];
        const float gyro_y = imu_sample_.gyro_rad[1U];
        const float gyro_z = imu_sample_.gyro_rad[2U];
        const float accel_x = imu_sample_.accel_m_s2[0U];
        const float accel_y = imu_sample_.accel_m_s2[1U];
        const float accel_z = imu_sample_.accel_m_s2[2U];

        input.vz_m_s = position_sample_.vz_m_s;
        input.thrust = thrust_sample_.achieved_thrust;
        input.rate_norm = std::sqrt(
            gyro_x * gyro_x + gyro_y * gyro_y + gyro_z * gyro_z);
        input.accel_norm = std::sqrt(
            accel_x * accel_x + accel_y * accel_y + accel_z * accel_z);

        const bool range_valid =
            range_sample_.valid && range_sample_.range_status == 0U &&
            range_sample_.signal_quality >= config_.minimum_range_quality &&
            std::isfinite(range_sample_.current_distance_m) &&
            std::isfinite(range_sample_.min_distance_m) &&
            std::isfinite(range_sample_.max_distance_m) &&
            range_sample_.min_distance_m > 0.0F &&
            range_sample_.max_distance_m > range_sample_.min_distance_m &&
            range_sample_.current_distance_m >= range_sample_.min_distance_m &&
            range_sample_.current_distance_m <= range_sample_.max_distance_m &&
            fresh(range_sample_.timestamp_sample, now_us,
                  config_.max_range_age_us) &&
            (range_sample_.timestamp == 0U || now_us >= range_sample_.timestamp) &&
            range_sample_.timestamp_sample <= position_sample_.timestamp_sample &&
            position_sample_.timestamp_sample - range_sample_.timestamp_sample <=
                config_.max_range_age_us &&
            position_sample_.hagl_valid &&
            std::isfinite(position_sample_.hagl_m) &&
            position_sample_.hagl_m >= 0.0F;

        input.tof_valid = range_valid;
        input.hagl_m = range_valid
            ? position_sample_.hagl_m
            : msg::kInvalidFloat;
        return input;
    }

    ClockNow clock_now_{nullptr};
    void* clock_context_{nullptr};
    std::atomic<bool> active_{false};

    middleware::uorb::Subscription<msg::SensorCombined> imu_subscription_;
    middleware::uorb::Subscription<msg::VehicleLocalPosition> position_subscription_;
    middleware::uorb::Subscription<msg::ControlAllocatorStatus> thrust_subscription_;
    middleware::uorb::Subscription<msg::DistanceSensor> range_subscription_;

    middleware::uorb::SubscriptionCallbackWorkItem<msg::SensorCombined,
        middleware::work_queue::WorkItem> imu_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::VehicleLocalPosition,
        middleware::work_queue::WorkItem> position_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::ControlAllocatorStatus,
        middleware::work_queue::WorkItem> thrust_callback_;
    middleware::uorb::SubscriptionCallbackWorkItem<msg::DistanceSensor,
        middleware::work_queue::WorkItem> range_callback_;

    middleware::uorb::Topic<msg::VehicleLandDetected>& output_topic_;
    LandDetectorModuleConfig config_{};
    MulticopterLandDetector detector_{};

    msg::SensorCombined imu_sample_{};
    msg::VehicleLocalPosition position_sample_{};
    msg::ControlAllocatorStatus thrust_sample_{};
    msg::DistanceSensor range_sample_{};
    bool last_update_valid_{false};
};

} // namespace shahbaz::modules::land_detector
