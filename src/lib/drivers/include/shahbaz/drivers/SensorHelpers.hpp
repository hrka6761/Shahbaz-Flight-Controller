/**
 * @file SensorHelpers.hpp
 * @brief Raw accelerometer/gyroscope scaling and message publication helpers.
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "messages.hpp"

namespace shahbaz::drivers {

/**
 * @brief Applies a caller-calibrated accelerometer scale and publishes SI data.
 *
 * Raw INT16_MIN/INT16_MAX samples are retained but marked as clipped. The
 * caller supplies both monotonic publication and sample timestamps.
 */
class AccelHelper final {
public:
    explicit AccelHelper(const float scale_m_s2_per_lsb) noexcept
        : scale_(scale_m_s2_per_lsb)
    {
    }

    /** @brief Convenience overload when publish and sample times are identical. */
    [[nodiscard]] bool publish(
        const std::int16_t raw[3U],
        const std::uint64_t time_us,
        msg::SensorAccel& out) const noexcept
    {
        return publish(raw, time_us, time_us, out);
    }

    [[nodiscard]] bool publish(
        const std::int16_t raw[3U],
        const std::uint64_t timestamp_us,
        const std::uint64_t timestamp_sample_us,
        msg::SensorAccel& out) const noexcept
    {
        out = msg::SensorAccel{};
        if (raw == nullptr || !std::isfinite(scale_) || scale_ <= 0.0F) {
            return false;
        }

        out.timestamp = timestamp_us;
        out.timestamp_sample = timestamp_sample_us;
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            const float converted = static_cast<float>(raw[axis]) * scale_;
            if (!std::isfinite(converted)) {
                out = msg::SensorAccel{};
                return false;
            }
            out.xyz_m_s2[axis] = converted;
            out.clipping = out.clipping || is_full_scale(raw[axis]);
        }
        out.valid = true;
        return true;
    }

private:
    [[nodiscard]] static constexpr bool is_full_scale(const std::int16_t value) noexcept
    {
        return value == std::numeric_limits<std::int16_t>::min() ||
               value == std::numeric_limits<std::int16_t>::max();
    }

    float scale_;
};

/**
 * @brief Applies a caller-calibrated gyroscope scale and publishes SI data.
 *
 * Raw INT16_MIN/INT16_MAX samples are retained but marked as clipped. The
 * caller supplies both monotonic publication and sample timestamps.
 */
class GyroHelper final {
public:
    explicit GyroHelper(const float scale_rad_s_per_lsb) noexcept
        : scale_(scale_rad_s_per_lsb)
    {
    }

    /** @brief Convenience overload when publish and sample times are identical. */
    [[nodiscard]] bool publish(
        const std::int16_t raw[3U],
        const std::uint64_t time_us,
        msg::SensorGyro& out) const noexcept
    {
        return publish(raw, time_us, time_us, out);
    }

    [[nodiscard]] bool publish(
        const std::int16_t raw[3U],
        const std::uint64_t timestamp_us,
        const std::uint64_t timestamp_sample_us,
        msg::SensorGyro& out) const noexcept
    {
        out = msg::SensorGyro{};
        if (raw == nullptr || !std::isfinite(scale_) || scale_ <= 0.0F) {
            return false;
        }

        out.timestamp = timestamp_us;
        out.timestamp_sample = timestamp_sample_us;
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            const float converted = static_cast<float>(raw[axis]) * scale_;
            if (!std::isfinite(converted)) {
                out = msg::SensorGyro{};
                return false;
            }
            out.xyz_rad_s[axis] = converted;
            out.clipping = out.clipping || is_full_scale(raw[axis]);
        }
        out.valid = true;
        return true;
    }

private:
    [[nodiscard]] static constexpr bool is_full_scale(const std::int16_t value) noexcept
    {
        return value == std::numeric_limits<std::int16_t>::min() ||
               value == std::numeric_limits<std::int16_t>::max();
    }

    float scale_;
};

} // namespace shahbaz::drivers
