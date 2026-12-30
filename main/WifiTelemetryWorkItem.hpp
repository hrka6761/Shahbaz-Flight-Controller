/**
 * @file WifiTelemetryWorkItem.hpp
 * @brief Bounded, freshness-checked MAVLink telemetry scheduling for the app.
 */
#pragma once

#include <cstdint>
#include <limits>

#include "FlightTopics.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/wifi_link/MavlinkTelemetryEncoder.hpp"
#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::app {

/**
 * @brief Encodes selected topic snapshots and queues them to the DTLS transport.
 *
 * The WorkItem owns only fixed-size copies of the latest topic values. The
 * encoder omits invalid/stale samples. Sending is a nonblocking enqueue into
 * DtlsServer's bounded TX queue; a failed enqueue is counted and never blocks
 * a flight-control WorkQueue.
 */
class WifiTelemetryWorkItem final : public middleware::work_queue::WorkItem {
public:
    using ClockNow = platform::hrt_abstime (*)(void*) noexcept;
    using Sender = bool (*)(void*, const mavlink_message_t&) noexcept;

    static constexpr std::uint32_t kRunIntervalUs = 5000U;

    WifiTelemetryWorkItem(
        middleware::work_queue::WorkQueue& queue,
        ClockNow clock_now,
        void* clock_context,
        platform::Mutex& state_mutex,
        FlightTopics& topics,
        Sender sender,
        void* sender_context,
        const modules::wifi_link::MavlinkIdentity& identity = {},
        const modules::wifi_link::TelemetryFreshnessConfig& freshness = {}) noexcept
        : WorkItem(queue, clock_now, clock_context),
          clock_now_(clock_now),
          clock_context_(clock_context),
          state_mutex_(state_mutex),
          vehicle_status_subscription_(topics.vehicle_status),
          imu_subscription_(topics.sensor_combined),
          barometer_subscription_(topics.sensor_baro),
          air_data_subscription_(topics.vehicle_air_data),
          distance_subscription_(topics.distance_sensor),
          hygrometer_subscription_(topics.sensor_hygrometer),
          link_status_subscription_(topics.link_status),
          sender_(sender),
          sender_context_(sender_context),
          identity_(identity),
          freshness_(freshness)
    {
    }

    WifiTelemetryWorkItem(const WifiTelemetryWorkItem&) = delete;
    WifiTelemetryWorkItem& operator=(const WifiTelemetryWorkItem&) = delete;

    [[nodiscard]] middleware::work_queue::WorkQueueStatus start() noexcept
    {
        if (!ready()) {
            return middleware::work_queue::WorkQueueStatus::InvalidArgument;
        }
        platform::LockGuard guard(state_mutex_);
        if (active_) {
            return middleware::work_queue::WorkQueueStatus::InvalidArgument;
        }
        reset_state();
        active_ = true;
        const auto status = ScheduleOnInterval(kRunIntervalUs);
        if (status != middleware::work_queue::WorkQueueStatus::Ok) {
            active_ = false;
            // A wake-notification failure may occur after the queue slot has
            // been committed. Remove any such slot before returning failure.
            (void)ScheduleClear();
        }
        return status;
    }

    [[nodiscard]] middleware::work_queue::WorkQueueStatus stop() noexcept
    {
        {
            platform::LockGuard guard(state_mutex_);
            active_ = false;
        }
        // ScheduleClear also cancels a currently executing recurrence. A
        // never-started/already-stopped item is considered successfully stopped.
        const auto status = ScheduleClear();
        return status == middleware::work_queue::WorkQueueStatus::NotScheduled
            ? middleware::work_queue::WorkQueueStatus::Ok
            : status;
    }

    [[nodiscard]] bool ready() const noexcept
    {
        return clock_now_ != nullptr && sender_ != nullptr &&
               identity_.valid() && freshness_.valid();
    }

    [[nodiscard]] std::uint32_t dropped_message_count() const noexcept
    {
        platform::LockGuard guard(state_mutex_);
        return dropped_message_count_;
    }

    [[nodiscard]] std::uint32_t clock_error_count() const noexcept
    {
        platform::LockGuard guard(state_mutex_);
        return clock_error_count_;
    }

    [[nodiscard]] std::uint32_t scheduler_error_count() const noexcept
    {
        platform::LockGuard guard(state_mutex_);
        return scheduler_error_count_;
    }

    void Run() noexcept override
    {
        platform::LockGuard guard(state_mutex_);
        if (!active_) {
            return;
        }

        const std::uint64_t now_us = clock_now_(clock_context_);
        if (now_us == 0U ||
            (last_run_us_ != 0U && now_us < last_run_us_)) {
            increment_saturating(clock_error_count_);
            last_run_us_ = now_us;
            schedule_next();
            return;
        }
        last_run_us_ = now_us;

        update_inputs();
        send_heartbeat(now_us);
        send_flight_time(now_us);
        send_highres_imu(now_us);
        send_scaled_pressure(now_us);
        send_altitude(now_us);
        send_distance(now_us);
        send_hygrometer(now_us);
        send_link_quality(now_us);

        schedule_next();
    }

private:
    static constexpr std::uint64_t kHeartbeatIntervalUs = 1000000ULL;
    static constexpr std::uint64_t kHighresImuIntervalUs = 20000ULL;
    static constexpr std::uint64_t kPressureIntervalUs = 40000ULL;
    static constexpr std::uint64_t kAltitudeIntervalUs = 40000ULL;
    static constexpr std::uint64_t kDistanceIntervalUs = 30000ULL;
    static constexpr std::uint64_t kHygrometerIntervalUs = 100000ULL;
    static constexpr std::uint64_t kLinkIntervalUs = 100000ULL;

    static void increment_saturating(std::uint32_t& value) noexcept
    {
        if (value != std::numeric_limits<std::uint32_t>::max()) {
            ++value;
        }
    }

    [[nodiscard]] static bool interval_due(
        const std::uint64_t now_us,
        const std::uint64_t last_us,
        const std::uint64_t interval_us) noexcept
    {
        return last_us == 0U ||
               (now_us >= last_us && now_us - last_us >= interval_us);
    }

    void reset_state() noexcept
    {
        vehicle_status_ = {};
        imu_ = {};
        barometer_ = {};
        air_data_ = {};
        distance_ = {};
        hygrometer_ = {};
        link_status_ = {};
        have_vehicle_status_ = false;
        have_imu_ = false;
        have_barometer_ = false;
        have_air_data_ = false;
        have_distance_ = false;
        have_hygrometer_ = false;
        have_link_status_ = false;
        last_run_us_ = 0U;
        last_heartbeat_send_us_ = 0U;
        last_flight_time_send_us_ = 0U;
        last_imu_send_us_ = 0U;
        last_imu_sample_us_ = 0U;
        last_pressure_send_us_ = 0U;
        last_pressure_sample_us_ = 0U;
        last_altitude_send_us_ = 0U;
        last_altitude_sample_us_ = 0U;
        last_distance_send_us_ = 0U;
        last_distance_sample_us_ = 0U;
        last_hygrometer_send_us_ = 0U;
        last_hygrometer_sample_us_ = 0U;
        last_link_send_us_ = 0U;
        last_rssi_sample_us_ = 0U;
        dropped_message_count_ = 0U;
        clock_error_count_ = 0U;
        scheduler_error_count_ = 0U;
    }

    void update_inputs() noexcept
    {
        have_vehicle_status_ =
            vehicle_status_subscription_.update(vehicle_status_) || have_vehicle_status_;
        have_imu_ = imu_subscription_.update(imu_) || have_imu_;
        have_barometer_ =
            barometer_subscription_.update(barometer_) || have_barometer_;
        have_air_data_ =
            air_data_subscription_.update(air_data_) || have_air_data_;
        have_distance_ =
            distance_subscription_.update(distance_) || have_distance_;
        have_hygrometer_ =
            hygrometer_subscription_.update(hygrometer_) || have_hygrometer_;
        have_link_status_ =
            link_status_subscription_.update(link_status_) || have_link_status_;
    }

    void send_encoded(const bool encoded, const mavlink_message_t& message) noexcept
    {
        if (encoded && !sender_(sender_context_, message)) {
            increment_saturating(dropped_message_count_);
        }
    }

    void send_heartbeat(const std::uint64_t now_us) noexcept
    {
        if (!have_vehicle_status_ ||
            !interval_due(now_us, last_heartbeat_send_us_, kHeartbeatIntervalUs)) {
            return;
        }
        mavlink_message_t message{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::heartbeat(
                vehicle_status_, now_us, identity_, message, freshness_)) {
            last_heartbeat_send_us_ = now_us;
            send_encoded(true, message);
        }
    }

    void send_flight_time(const std::uint64_t now_us) noexcept
    {
        if (!have_vehicle_status_ ||
            !interval_due(now_us, last_flight_time_send_us_, kHeartbeatIntervalUs)) {
            return;
        }
        mavlink_message_t message{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::flight_time(
                vehicle_status_, now_us, identity_, message, freshness_)) {
            last_flight_time_send_us_ = now_us;
            send_encoded(true, message);
        }
    }

    void send_highres_imu(const std::uint64_t now_us) noexcept
    {
        if (!have_imu_ || imu_.timestamp_sample == 0U ||
            imu_.timestamp_sample == last_imu_sample_us_ ||
            !interval_due(now_us, last_imu_send_us_, kHighresImuIntervalUs)) {
            return;
        }
        last_imu_sample_us_ = imu_.timestamp_sample;
        mavlink_message_t message{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::highres_imu(
                imu_, now_us, identity_, message, freshness_)) {
            last_imu_send_us_ = now_us;
            send_encoded(true, message);
        }
    }

    void send_scaled_pressure(const std::uint64_t now_us) noexcept
    {
        if (!have_barometer_ || barometer_.timestamp_sample == 0U ||
            barometer_.timestamp_sample == last_pressure_sample_us_ ||
            !interval_due(now_us, last_pressure_send_us_, kPressureIntervalUs)) {
            return;
        }
        last_pressure_sample_us_ = barometer_.timestamp_sample;
        mavlink_message_t message{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::scaled_pressure(
                barometer_, now_us, identity_, message, freshness_)) {
            last_pressure_send_us_ = now_us;
            send_encoded(true, message);
        }
    }

    void send_altitude(const std::uint64_t now_us) noexcept
    {
        if (!have_air_data_ || air_data_.timestamp_sample == 0U ||
            air_data_.timestamp_sample == last_altitude_sample_us_ ||
            !interval_due(now_us, last_altitude_send_us_, kAltitudeIntervalUs)) {
            return;
        }
        last_altitude_sample_us_ = air_data_.timestamp_sample;
        mavlink_message_t message{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::altitude(
                air_data_, now_us, identity_, message, freshness_)) {
            last_altitude_send_us_ = now_us;
            send_encoded(true, message);
        }
    }

    void send_distance(const std::uint64_t now_us) noexcept
    {
        if (!have_distance_ || distance_.timestamp_sample == 0U ||
            distance_.timestamp_sample == last_distance_sample_us_ ||
            !interval_due(now_us, last_distance_send_us_, kDistanceIntervalUs)) {
            return;
        }
        last_distance_sample_us_ = distance_.timestamp_sample;
        mavlink_message_t message{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::distance_sensor(
                distance_, now_us, identity_, message, freshness_)) {
            last_distance_send_us_ = now_us;
            send_encoded(true, message);
        }
    }

    void send_hygrometer(const std::uint64_t now_us) noexcept
    {
        if (!have_hygrometer_ || hygrometer_.timestamp_sample == 0U ||
            hygrometer_.timestamp_sample == last_hygrometer_sample_us_ ||
            !interval_due(now_us, last_hygrometer_send_us_, kHygrometerIntervalUs)) {
            return;
        }
        last_hygrometer_sample_us_ = hygrometer_.timestamp_sample;
        mavlink_message_t message{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::hygrometer(
                hygrometer_, now_us, identity_, message, freshness_)) {
            last_hygrometer_send_us_ = now_us;
            send_encoded(true, message);
        }
    }

    void send_link_quality(const std::uint64_t now_us) noexcept
    {
        if (!have_link_status_ || link_status_.rssi_timestamp_sample == 0U ||
            link_status_.rssi_timestamp_sample == last_rssi_sample_us_ ||
            !interval_due(now_us, last_link_send_us_, kLinkIntervalUs)) {
            return;
        }
        last_rssi_sample_us_ = link_status_.rssi_timestamp_sample;
        mavlink_message_t quality{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::wifi_quality(
                link_status_, now_us, identity_, quality, freshness_)) {
            send_encoded(true, quality);
        }
        mavlink_message_t rssi{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::wifi_rssi(
                link_status_, now_us, identity_, rssi, freshness_)) {
            send_encoded(true, rssi);
        }
        last_link_send_us_ = now_us;
    }

    void schedule_next() noexcept
    {
        if (ScheduleOnInterval(kRunIntervalUs) !=
            middleware::work_queue::WorkQueueStatus::Ok) {
            active_ = false;
            increment_saturating(scheduler_error_count_);
            (void)ScheduleClear();
        }
    }

    ClockNow clock_now_{nullptr};
    void* clock_context_{nullptr};
    platform::Mutex& state_mutex_;
    middleware::uorb::Subscription<msg::VehicleStatus> vehicle_status_subscription_;
    middleware::uorb::Subscription<msg::SensorCombined> imu_subscription_;
    middleware::uorb::Subscription<msg::SensorBaro> barometer_subscription_;
    middleware::uorb::Subscription<msg::VehicleAirData> air_data_subscription_;
    middleware::uorb::Subscription<msg::DistanceSensor> distance_subscription_;
    middleware::uorb::Subscription<msg::SensorHygrometer> hygrometer_subscription_;
    middleware::uorb::Subscription<msg::LinkStatus> link_status_subscription_;
    Sender sender_{nullptr};
    void* sender_context_{nullptr};
    modules::wifi_link::MavlinkIdentity identity_{};
    modules::wifi_link::TelemetryFreshnessConfig freshness_{};

    msg::VehicleStatus vehicle_status_{};
    msg::SensorCombined imu_{};
    msg::SensorBaro barometer_{};
    msg::VehicleAirData air_data_{};
    msg::DistanceSensor distance_{};
    msg::SensorHygrometer hygrometer_{};
    msg::LinkStatus link_status_{};

    std::uint64_t last_run_us_{0U};
    std::uint64_t last_heartbeat_send_us_{0U};
    std::uint64_t last_flight_time_send_us_{0U};
    std::uint64_t last_imu_send_us_{0U};
    std::uint64_t last_imu_sample_us_{0U};
    std::uint64_t last_pressure_send_us_{0U};
    std::uint64_t last_pressure_sample_us_{0U};
    std::uint64_t last_altitude_send_us_{0U};
    std::uint64_t last_altitude_sample_us_{0U};
    std::uint64_t last_distance_send_us_{0U};
    std::uint64_t last_distance_sample_us_{0U};
    std::uint64_t last_hygrometer_send_us_{0U};
    std::uint64_t last_hygrometer_sample_us_{0U};
    std::uint64_t last_link_send_us_{0U};
    std::uint64_t last_rssi_sample_us_{0U};
    std::uint32_t dropped_message_count_{0U};
    std::uint32_t clock_error_count_{0U};
    std::uint32_t scheduler_error_count_{0U};
    bool have_vehicle_status_{false};
    bool have_imu_{false};
    bool have_barometer_{false};
    bool have_air_data_{false};
    bool have_distance_{false};
    bool have_hygrometer_{false};
    bool have_link_status_{false};
    bool active_{false};
};

} // namespace shahbaz::app
