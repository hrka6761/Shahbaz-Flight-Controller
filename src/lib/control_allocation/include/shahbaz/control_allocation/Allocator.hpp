/**
 * @file Allocator.hpp
 * @brief Configurable quad motor mixer with roll/pitch priority and yaw desaturation.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace shahbaz::control_allocation {

struct ControlDemand final {
    float roll{0.0F};
    float pitch{0.0F};
    float yaw{0.0F};
    float thrust{0.0F};
};

/**
 * @brief Four motor rows with roll, pitch and yaw coefficients.
 * The collective thrust component is added separately.
 */
struct AllocationMatrix final {
    std::array<std::array<float, 3>, 4> axis{{
        {{ 1.0F, -1.0F,  1.0F}},
        {{-1.0F, -1.0F, -1.0F}},
        {{ 1.0F,  1.0F, -1.0F}},
        {{-1.0F,  1.0F,  1.0F}}
    }};
};

enum class AllocationLimitReason : std::uint8_t {
    None,
    RollPitchPriority,
    YawLimit,
    ThrustLimit,
    MotorLimit,
    InvalidInput,
    InvalidMatrix
};

struct AllocationResult final {
    std::array<float, 4> motor{};
    std::array<bool, 4> saturation_positive{};
    std::array<bool, 4> saturation_negative{};
    float roll_pitch_scale{1.0F};
    float yaw_scale{1.0F};
    float limiting_scale{1.0F};
    float achieved_thrust{0.0F};
    AllocationLimitReason limiting_reason{AllocationLimitReason::InvalidInput};
    bool valid{false};
};

class QuadAllocator final {
public:
    QuadAllocator() noexcept
    {
        (void)configure(AllocationMatrix{});
    }

    explicit QuadAllocator(const AllocationMatrix& matrix) noexcept
    {
        (void)configure(matrix);
    }

    /**
     * @brief Validate and install a mixing matrix.
     * Each control axis must provide positive and negative authority and the
     * three columns must be linearly independent. Invalid updates are atomic.
     */
    [[nodiscard]] bool configure(const AllocationMatrix& matrix) noexcept
    {
        if (!validMatrix(matrix)) {
            return false;
        }
        matrix_ = matrix;
        configured_ = true;
        return true;
    }

    [[nodiscard]] bool configured() const noexcept { return configured_; }

    [[nodiscard]] AllocationResult allocate(const ControlDemand& demand) const noexcept
    {
        AllocationResult result{};
        if (!configured_) {
            result.limiting_reason = AllocationLimitReason::InvalidMatrix;
            return result;
        }

        if (!std::isfinite(demand.roll) ||
            !std::isfinite(demand.pitch) ||
            !std::isfinite(demand.yaw) ||
            !std::isfinite(demand.thrust) ||
            demand.thrust < 0.0F || demand.thrust > 1.0F) {
            result.limiting_reason = AllocationLimitReason::InvalidInput;
            return result;
        }

        // Double intermediates prevent finite float requests/coefficient products
        // from overflowing before desaturation and clamping.
        std::array<double, 4> roll_pitch{};
        std::array<double, 4> yaw{};
        double min_roll_pitch = 0.0;
        double max_roll_pitch = 0.0;

        for (std::size_t motor = 0U; motor < 4U; ++motor) {
            const auto& coefficients = matrix_.axis[motor];
            roll_pitch[motor] =
                static_cast<double>(coefficients[0]) * demand.roll +
                static_cast<double>(coefficients[1]) * demand.pitch;
            yaw[motor] = static_cast<double>(coefficients[2]) * demand.yaw;
            min_roll_pitch = std::min(min_roll_pitch, roll_pitch[motor]);
            max_roll_pitch = std::max(max_roll_pitch, roll_pitch[motor]);
        }

        const double roll_pitch_span = max_roll_pitch - min_roll_pitch;
        double roll_pitch_scale = 1.0;
        if (roll_pitch_span > 1.0) {
            roll_pitch_scale = 1.0 / roll_pitch_span;
            for (double& value : roll_pitch) {
                value *= roll_pitch_scale;
            }
            min_roll_pitch *= roll_pitch_scale;
            max_roll_pitch *= roll_pitch_scale;
        }

        // Preserve roll/pitch authority first; shift collective thrust only
        // into the remaining common motor interval.
        const double requested_thrust = demand.thrust;
        const double min_collective = -min_roll_pitch;
        const double max_collective = 1.0 - max_roll_pitch;
        const double collective = std::clamp(
            requested_thrust, min_collective, max_collective);
        const bool thrust_limited = collective != requested_thrust;

        // Then scale yaw symmetrically as far as the remaining motor headroom allows.
        double yaw_scale = 1.0;
        for (std::size_t motor = 0U; motor < 4U; ++motor) {
            const double baseline = collective + roll_pitch[motor];
            if (yaw[motor] > 0.0) {
                yaw_scale = std::min(yaw_scale, (1.0 - baseline) / yaw[motor]);
            } else if (yaw[motor] < 0.0) {
                yaw_scale = std::min(yaw_scale, (0.0 - baseline) / yaw[motor]);
            }
        }
        yaw_scale = std::clamp(yaw_scale, 0.0, 1.0);

        bool motor_limited = false;
        double motor_sum = 0.0;
        for (std::size_t motor = 0U; motor < 4U; ++motor) {
            const double raw = collective + roll_pitch[motor] + yaw_scale * yaw[motor];
            const double bounded = std::clamp(raw, 0.0, 1.0);
            motor_limited = motor_limited || (bounded != raw);
            result.motor[motor] = static_cast<float>(bounded);
            motor_sum += bounded;
        }

        result.roll_pitch_scale = static_cast<float>(roll_pitch_scale);
        result.yaw_scale = static_cast<float>(yaw_scale);
        result.achieved_thrust = static_cast<float>(motor_sum * 0.25);

        double limiting_scale = std::min(roll_pitch_scale, yaw_scale);
        if (requested_thrust > 0.0 && collective < requested_thrust) {
            limiting_scale = std::min(limiting_scale, collective / requested_thrust);
        }
        result.limiting_scale = static_cast<float>(
            std::clamp(limiting_scale, 0.0, 1.0));

        const bool roll_pitch_limited = roll_pitch_scale < 1.0;
        const bool yaw_limited = yaw_scale < 1.0;
        if (roll_pitch_limited) {
            result.saturation_positive[0] = demand.roll > 0.0F;
            result.saturation_negative[0] = demand.roll < 0.0F;
            result.saturation_positive[1] = demand.pitch > 0.0F;
            result.saturation_negative[1] = demand.pitch < 0.0F;
        }
        if (yaw_limited) {
            result.saturation_positive[2] = demand.yaw > 0.0F;
            result.saturation_negative[2] = demand.yaw < 0.0F;
        }
        if (thrust_limited) {
            // A collective shift upward is positive thrust saturation; a shift
            // downward is negative thrust saturation.
            result.saturation_positive[3] = collective > requested_thrust;
            result.saturation_negative[3] = collective < requested_thrust;
        }

        if (roll_pitch_limited) {
            result.limiting_reason = AllocationLimitReason::RollPitchPriority;
        } else if (yaw_limited) {
            result.limiting_reason = AllocationLimitReason::YawLimit;
        } else if (thrust_limited) {
            result.limiting_reason = AllocationLimitReason::ThrustLimit;
        } else if (motor_limited) {
            result.limiting_reason = AllocationLimitReason::MotorLimit;
        } else {
            result.limiting_reason = AllocationLimitReason::None;
        }

        result.valid = true;
        return result;
    }

private:
    [[nodiscard]] static bool validMatrix(const AllocationMatrix& matrix) noexcept
    {
        bool positive[3]{false, false, false};
        bool negative[3]{false, false, false};
        double gram[3][3]{};
        double max_abs = 0.0;

        for (std::size_t row = 0U; row < 4U; ++row) {
            for (std::size_t axis = 0U; axis < 3U; ++axis) {
                const float value = matrix.axis[row][axis];
                if (!std::isfinite(value)) {
                    return false;
                }
                const double coefficient = value;
                positive[axis] = positive[axis] || coefficient > 0.0;
                negative[axis] = negative[axis] || coefficient < 0.0;
                max_abs = std::max(max_abs, std::fabs(coefficient));
            }
        }

        if (max_abs == 0.0) {
            return false;
        }
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            if (!positive[axis] || !negative[axis]) {
                return false;
            }
        }

        // Require independent roll, pitch and yaw columns. This rejects a
        // singular mixer that would silently discard one control dimension.
        for (std::size_t left = 0U; left < 3U; ++left) {
            for (std::size_t right = 0U; right < 3U; ++right) {
                for (std::size_t row = 0U; row < 4U; ++row) {
                    gram[left][right] +=
                        static_cast<double>(matrix.axis[row][left]) *
                        static_cast<double>(matrix.axis[row][right]);
                }
            }
        }

        const double determinant =
            gram[0][0] * (gram[1][1] * gram[2][2] - gram[1][2] * gram[2][1]) -
            gram[0][1] * (gram[1][0] * gram[2][2] - gram[1][2] * gram[2][0]) +
            gram[0][2] * (gram[1][0] * gram[2][1] - gram[1][1] * gram[2][0]);
        const double scale = max_abs * max_abs * max_abs;
        const double determinant_floor = scale * scale * 1.0e-10;
        return std::isfinite(determinant) &&
               std::isfinite(determinant_floor) &&
               determinant > determinant_floor;
    }

    AllocationMatrix matrix_{};
    bool configured_{false};
};

} // namespace shahbaz::control_allocation
