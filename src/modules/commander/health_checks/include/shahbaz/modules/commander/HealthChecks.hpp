/**
 * @file HealthChecks.hpp
 * @brief Explicit arm prerequisites and failure bitmask.
 */
#pragma once

#include <cstdint>

#include "messages.hpp"

namespace shahbaz::modules::commander {

enum HealthFailure : std::uint16_t {
    NoFailure = 0U,
    ImuInvalid = 1U << 0U,
    BarometerInvalid = 1U << 1U,
    TofInvalid = 1U << 2U,
    AttitudeInvalid = 1U << 3U,
    VerticalEstimateInvalid = 1U << 4U,
    LinkUnauthenticated = 1U << 5U,
    HeartbeatMissing = 1U << 6U,
    StaleData = 1U << 7U,
    ImuStale = 1U << 8U,
    BarometerStale = 1U << 9U,
    TofStale = 1U << 10U,
    AttitudeStale = 1U << 11U,
    VerticalEstimateStale = 1U << 12U,
    LinkStale = 1U << 13U
};

struct HealthResult final {
    std::uint16_t failures{NoFailure};

    [[nodiscard]] bool can_arm() const noexcept
    {
        return failures == NoFailure;
    }
};

struct HealthInputs final {
    msg::SensorCombined imu{};
    msg::VehicleAirData air{};
    msg::DistanceSensor tof{};
    msg::VehicleAttitude attitude{};
    msg::VehicleLocalPosition position{};
    msg::LinkStatus link{};
};

class HealthChecks final {
public:
    explicit HealthChecks(const std::uint64_t max_age_us = 250000U) noexcept
        : max_age_us_(max_age_us)
    {
    }

    [[nodiscard]] HealthResult evaluate(
        const HealthInputs& input,
        const std::uint64_t now_us) const noexcept
    {
        HealthResult result{};
        check_sample(
            input.imu.valid, input.imu.timestamp_sample, now_us,
            ImuInvalid, ImuStale, result);
        check_sample(
            input.air.valid, input.air.timestamp_sample, now_us,
            BarometerInvalid, BarometerStale, result);
        check_sample(
            input.tof.valid, input.tof.timestamp_sample, now_us,
            TofInvalid, TofStale, result);
        check_sample(
            input.attitude.valid, input.attitude.timestamp_sample, now_us,
            AttitudeInvalid, AttitudeStale, result);

        if (!input.position.z_valid || !input.position.vz_valid) {
            result.failures |= VerticalEstimateInvalid;
        } else {
            check_sample(
                true, input.position.timestamp_sample, now_us,
                VerticalEstimateInvalid, VerticalEstimateStale, result);
        }

        check_link(input.link, now_us, result);
        return result;
    }

private:
    void check_sample(
        const bool valid,
        const std::uint64_t timestamp_sample,
        const std::uint64_t now_us,
        const HealthFailure failure,
        const HealthFailure stale_failure,
        HealthResult& result) const noexcept
    {
        if (!valid) {
            result.failures |= failure;
            return;
        }

        if (now_us == 0U || timestamp_sample == 0U ||
            timestamp_sample > now_us ||
            (now_us - timestamp_sample) > max_age_us_) {
            result.failures |= static_cast<std::uint16_t>(StaleData | stale_failure);
        }
    }

    void check_link(
        const msg::LinkStatus& link,
        const std::uint64_t now_us,
        HealthResult& result) const noexcept
    {
        if (!link.valid || !link.connected) {
            result.failures |= LinkUnauthenticated;
        }

        if (!link.heartbeat_valid) {
            result.failures |= HeartbeatMissing;
        }

        // LinkStatus.timestamp is refreshed by WifiLink::tick(); its sample
        // timestamp identifies the most recent validated GCS heartbeat.
        if (now_us == 0U || link.timestamp == 0U ||
            link.timestamp > now_us ||
            (now_us - link.timestamp) > max_age_us_ ||
            link.timestamp_sample == 0U ||
            link.timestamp_sample > now_us) {
            result.failures |= static_cast<std::uint16_t>(StaleData | LinkStale);
        }
    }

    std::uint64_t max_age_us_{250000U};
};

} // namespace shahbaz::modules::commander
