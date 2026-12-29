/**
 * @file EkfCore.hpp
 * @brief Allocation-free 10-state error-state attitude and vertical EKF.
 *
 * The quaternion maps body-FRD vectors into local NED. Positive z and vz are
 * down. Accelerometer input is specific force in body-FRD (at rest it is
 * approximately [0, 0, -g]). No absolute heading observation is assumed.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "shahbaz/math/Vector.hpp"
#include "shahbaz/system/RingBuffer.hpp"

namespace shahbaz::modules::ekf {

enum class ErrorStateIndex : std::size_t {
    AttitudeX = 0U, AttitudeY = 1U, AttitudeZ = 2U,
    VelocityDown = 3U, PositionDown = 4U,
    GyroBiasX = 5U, GyroBiasY = 6U, GyroBiasZ = 7U,
    AccelBiasDown = 8U, BarometerOffset = 9U
};

struct EulerAngles final {
    float roll_rad{0.0F};
    float pitch_rad{0.0F};
    float yaw_rad{0.0F};
};

struct EkfConfig final {
    float gravity_m_s2{9.80665F};
    float gyro_noise_rad_s_sqrt_hz{0.015F};
    float accel_noise_m_s2_sqrt_hz{0.18F};
    float gyro_bias_random_walk{0.0005F};
    float accel_bias_random_walk{0.015F};
    float barometer_offset_random_walk{0.02F};
    float gravity_measurement_variance{0.0025F};
    float gravity_norm_min_g{0.85F};
    float gravity_norm_max_g{1.15F};
    float gravity_residual_gate_m_s2{1.8F};
    float minimum_covariance{1.0e-9F};
    float maximum_covariance{1.0e6F};
    float maximum_predict_dt_s{0.02F};

    [[nodiscard]] bool valid() const noexcept
    {
        return std::isfinite(gravity_m_s2) && gravity_m_s2 > 0.0F &&
               std::isfinite(gyro_noise_rad_s_sqrt_hz) &&
               gyro_noise_rad_s_sqrt_hz > 0.0F &&
               std::isfinite(accel_noise_m_s2_sqrt_hz) &&
               accel_noise_m_s2_sqrt_hz > 0.0F &&
               std::isfinite(gyro_bias_random_walk) && gyro_bias_random_walk >= 0.0F &&
               std::isfinite(accel_bias_random_walk) && accel_bias_random_walk >= 0.0F &&
               std::isfinite(barometer_offset_random_walk) &&
               barometer_offset_random_walk >= 0.0F &&
               std::isfinite(gravity_measurement_variance) &&
               gravity_measurement_variance > 0.0F &&
               std::isfinite(gravity_norm_min_g) && gravity_norm_min_g > 0.0F &&
               std::isfinite(gravity_norm_max_g) &&
               gravity_norm_max_g > gravity_norm_min_g &&
               std::isfinite(gravity_residual_gate_m_s2) &&
               gravity_residual_gate_m_s2 > 0.0F &&
               std::isfinite(minimum_covariance) && minimum_covariance > 0.0F &&
               std::isfinite(maximum_covariance) &&
               maximum_covariance > minimum_covariance &&
               std::isfinite(maximum_predict_dt_s) && maximum_predict_dt_s > 0.0F;
    }
};

struct ImuSample final {
    std::uint64_t timestamp_sample_us{0U};
    math::Vector3f gyro_rad_s{};
    math::Vector3f specific_force_m_s2{};
};

struct ImuDelta final {
    std::uint64_t timestamp_start_us{0U};
    std::uint64_t timestamp_end_us{0U};
    float dt_s{0.0F};
    math::Vector3f delta_angle_rad{};
    math::Vector3f delta_velocity_m_s{};
    bool valid{false};
};

class ImuDownSampler final {
public:
    explicit ImuDownSampler(
        const std::uint64_t output_interval_us = 4000U,
        const std::uint64_t maximum_sample_gap_us = 10000U) noexcept
        : output_interval_us_(output_interval_us),
          maximum_sample_gap_us_(maximum_sample_gap_us)
    {
    }

    [[nodiscard]] bool valid_config() const noexcept
    {
        return output_interval_us_ > 0U && maximum_sample_gap_us_ > 0U;
    }

    [[nodiscard]] bool push(const ImuSample& sample, ImuDelta& output) noexcept
    {
        output = ImuDelta{};
        if (!valid_config() || !sample.gyro_rad_s.is_finite() ||
            !sample.specific_force_m_s2.is_finite()) {
            reset();
            return false;
        }
        if (!have_previous_) {
            previous_ = sample;
            window_start_us_ = sample.timestamp_sample_us;
            have_previous_ = true;
            return false;
        }
        if (sample.timestamp_sample_us <= previous_.timestamp_sample_us) {
            reset();
            return false;
        }
        const std::uint64_t interval_us =
            sample.timestamp_sample_us - previous_.timestamp_sample_us;
        if (interval_us > maximum_sample_gap_us_) {
            reset();
            previous_ = sample;
            window_start_us_ = sample.timestamp_sample_us;
            have_previous_ = true;
            return false;
        }
        const float dt_s = static_cast<float>(interval_us) * 1.0e-6F;
        if (!std::isfinite(dt_s) || dt_s <= 0.0F) {
            reset();
            return false;
        }
        accumulated_angle_ +=
            (previous_.gyro_rad_s + sample.gyro_rad_s) * (0.5F * dt_s);
        accumulated_velocity_ +=
            (previous_.specific_force_m_s2 + sample.specific_force_m_s2) * (0.5F * dt_s);
        accumulated_dt_s_ += dt_s;
        previous_ = sample;

        if (!accumulated_angle_.is_finite() ||
            !accumulated_velocity_.is_finite() ||
            !std::isfinite(accumulated_dt_s_)) {
            reset();
            return false;
        }
        if (sample.timestamp_sample_us - window_start_us_ < output_interval_us_) {
            return false;
        }

        output.timestamp_start_us = window_start_us_;
        output.timestamp_end_us = sample.timestamp_sample_us;
        output.dt_s = accumulated_dt_s_;
        output.delta_angle_rad = accumulated_angle_;
        output.delta_velocity_m_s = accumulated_velocity_;
        output.valid = true;
        window_start_us_ = sample.timestamp_sample_us;
        accumulated_angle_ = {};
        accumulated_velocity_ = {};
        accumulated_dt_s_ = 0.0F;
        return true;
    }

    void reset() noexcept
    {
        previous_ = ImuSample{};
        window_start_us_ = 0U;
        accumulated_angle_ = {};
        accumulated_velocity_ = {};
        accumulated_dt_s_ = 0.0F;
        have_previous_ = false;
    }

private:
    std::uint64_t output_interval_us_{4000U};
    std::uint64_t maximum_sample_gap_us_{10000U};
    ImuSample previous_{};
    std::uint64_t window_start_us_{0U};
    math::Vector3f accumulated_angle_{};
    math::Vector3f accumulated_velocity_{};
    float accumulated_dt_s_{0.0F};
    bool have_previous_{false};
};

template <typename T>
struct TimedMeasurement final {
    std::uint64_t timestamp_sample_us{0U};
    T value{};
};

template <typename T, std::size_t Capacity>
class DelayedMeasurementBuffer final {
public:
    [[nodiscard]] bool push(
        const std::uint64_t timestamp_sample_us,
        const T& value) noexcept
    {
        if (have_timestamp_ && timestamp_sample_us <= last_timestamp_us_) {
            return false;
        }
        (void)buffer_.push_overwrite(TimedMeasurement<T>{timestamp_sample_us, value});
        last_timestamp_us_ = timestamp_sample_us;
        have_timestamp_ = true;
        return true;
    }

    [[nodiscard]] bool latest_at_or_before(
        const std::uint64_t timestamp_us,
        TimedMeasurement<T>& output) const noexcept
    {
        bool found = false;
        auto copy = buffer_;
        TimedMeasurement<T> current{};
        while (copy.pop(current)) {
            if (current.timestamp_sample_us <= timestamp_us) {
                output = current;
                found = true;
            } else {
                break;
            }
        }
        return found;
    }

    [[nodiscard]] std::size_t size() const noexcept { return buffer_.size(); }
    [[nodiscard]] bool empty() const noexcept { return buffer_.empty(); }

    void clear() noexcept
    {
        buffer_.clear();
        last_timestamp_us_ = 0U;
        have_timestamp_ = false;
    }

private:
    system::RingBuffer<TimedMeasurement<T>, Capacity> buffer_{};
    std::uint64_t last_timestamp_us_{0U};
    bool have_timestamp_{false};
};

class EkfCore final {
public:
    static constexpr std::size_t kErrorStateSize = 10U;
    static constexpr std::size_t kCovarianceSize = kErrorStateSize * kErrorStateSize;
    static constexpr float kGravityMps2 = 9.80665F;

    struct State final {
        std::array<float, 4U> q{{1.0F, 0.0F, 0.0F, 0.0F}};
        float z_down{0.0F};
        float vz_down{0.0F};
        std::array<float, 3U> gyro_bias{};
        float accel_z_bias{0.0F};
        float baro_offset{0.0F};
    };

    using CovarianceMatrix = std::array<float, kCovarianceSize>;
    using ErrorVector = std::array<float, kErrorStateSize>;

    explicit EkfCore(EkfConfig config = {}) noexcept : config_(config)
    {
        reset();
    }

    [[nodiscard]] const State& state() const noexcept { return state_; }
    [[nodiscard]] const EkfConfig& config() const noexcept { return config_; }
    [[nodiscard]] const CovarianceMatrix& covariance_matrix() const noexcept
    {
        return covariance_;
    }

    [[nodiscard]] std::array<float, kErrorStateSize> covariance() const noexcept
    {
        std::array<float, kErrorStateSize> diagonal{};
        for (std::size_t i = 0U; i < kErrorStateSize; ++i) {
            diagonal[i] = covariance_[index(i, i)];
        }
        return diagonal;
    }

    [[nodiscard]] float covariance_at(
        const std::size_t row, const std::size_t column) const noexcept
    {
        if (row >= kErrorStateSize || column >= kErrorStateSize) return NAN;
        return covariance_[index(row, column)];
    }

    [[nodiscard]] EulerAngles attitude() const noexcept
    {
        const float w = state_.q[0U];
        const float x = state_.q[1U];
        const float y = state_.q[2U];
        const float z = state_.q[3U];
        EulerAngles angles{};
        angles.roll_rad = std::atan2(
            2.0F * (w * x + y * z), 1.0F - 2.0F * (x * x + y * y));
        angles.pitch_rad = std::asin(std::clamp(
            2.0F * (w * y - z * x), -1.0F, 1.0F));
        angles.yaw_rad = std::atan2(
            2.0F * (w * z + x * y), 1.0F - 2.0F * (y * y + z * z));
        return angles;
    }

    [[nodiscard]] bool predict(
        math::Vector3f gyro_rad_s,
        const math::Vector3f specific_force_m_s2,
        const float dt_s) noexcept
    {
        if (!config_.valid() || !gyro_rad_s.is_finite() ||
            !specific_force_m_s2.is_finite() || !std::isfinite(dt_s) ||
            dt_s <= 0.0F || dt_s > config_.maximum_predict_dt_s) {
            return false;
        }

        State next_state = state_;
        gyro_rad_s = gyro_rad_s - math::Vector3f{
            state_.gyro_bias[0U], state_.gyro_bias[1U], state_.gyro_bias[2U]};
        const auto rotation_delta = quaternion_from_rotation_vector(gyro_rad_s * dt_s);
        next_state.q = quaternion_multiply(state_.q, rotation_delta);
        if (!normalize_quaternion(next_state.q)) return false;

        const math::Vector3f specific_force_ned =
            rotate_body_to_ned(next_state.q, specific_force_m_s2);
        const float acceleration_down =
            specific_force_ned.z + config_.gravity_m_s2 - state_.accel_z_bias;
        if (!std::isfinite(acceleration_down)) return false;

        next_state.z_down +=
            state_.vz_down * dt_s + 0.5F * acceleration_down * dt_s * dt_s;
        next_state.vz_down += acceleration_down * dt_s;

        CovarianceMatrix transition{};
        for (std::size_t i = 0U; i < kErrorStateSize; ++i) {
            transition[index(i, i)] = 1.0F;
        }

        // Right-error attitude model: d(theta)/dt = -[omega]x theta - delta(bg).
        const float wx = gyro_rad_s.x;
        const float wy = gyro_rad_s.y;
        const float wz = gyro_rad_s.z;
        const float skew[3U][3U]{
            {0.0F, -wz, wy}, {wz, 0.0F, -wx}, {-wy, wx, 0.0F}};
        for (std::size_t row = 0U; row < 3U; ++row) {
            for (std::size_t column = 0U; column < 3U; ++column) {
                transition[index(row, column)] -= skew[row][column] * dt_s;
            }
            transition[index(row, 5U + row)] = -dt_s;
        }

        // d(a_down)/d(theta) = f_body x R(q)^T * e_down.
        const math::Vector3f down_axis_body =
            rotate_ned_to_body(next_state.q, {0.0F, 0.0F, 1.0F});
        const math::Vector3f vertical_gradient =
            specific_force_m_s2.cross(down_axis_body);
        transition[index(3U, 0U)] = vertical_gradient.x * dt_s;
        transition[index(3U, 1U)] = vertical_gradient.y * dt_s;
        transition[index(3U, 2U)] = vertical_gradient.z * dt_s;
        transition[index(3U, 8U)] = -dt_s;
        transition[index(4U, 3U)] = dt_s;
        transition[index(4U, 0U)] = 0.5F * vertical_gradient.x * dt_s * dt_s;
        transition[index(4U, 1U)] = 0.5F * vertical_gradient.y * dt_s * dt_s;
        transition[index(4U, 2U)] = 0.5F * vertical_gradient.z * dt_s * dt_s;
        transition[index(4U, 8U)] = -0.5F * dt_s * dt_s;

        CovarianceMatrix next_covariance{};
        propagate_covariance(transition, dt_s, next_covariance);
        if (!stabilize_covariance(next_covariance) || !finite_state(next_state)) {
            return false;
        }
        state_ = next_state;
        covariance_ = next_covariance;
        return true;
    }

    [[nodiscard]] bool predict(const ImuDelta& delta) noexcept
    {
        if (!delta.valid || !std::isfinite(delta.dt_s) || delta.dt_s <= 0.0F ||
            !delta.delta_angle_rad.is_finite() ||
            !delta.delta_velocity_m_s.is_finite()) {
            return false;
        }
        return predict(
            delta.delta_angle_rad / delta.dt_s,
            delta.delta_velocity_m_s / delta.dt_s,
            delta.dt_s);
    }

    [[nodiscard]] bool update_gravity(
        const math::Vector3f measured_specific_force_body,
        const float variance = -1.0F) noexcept
    {
        if (!config_.valid() || !measured_specific_force_body.is_finite()) {
            return false;
        }
        const float magnitude = measured_specific_force_body.norm();
        const float minimum = config_.gravity_m_s2 * config_.gravity_norm_min_g;
        const float maximum = config_.gravity_m_s2 * config_.gravity_norm_max_g;
        if (!std::isfinite(magnitude) || magnitude < minimum || magnitude > maximum) {
            return false;
        }

        const math::Vector3f measured_direction =
            measured_specific_force_body / magnitude;
        const math::Vector3f down_body =
            rotate_ned_to_body(state_.q, {0.0F, 0.0F, 1.0F});
        const math::Vector3f predicted_direction = -down_body;
        const math::Vector3f residual = measured_direction - predicted_direction;
        if (!residual.is_finite() ||
            residual.norm() * config_.gravity_m_s2 >
                config_.gravity_residual_gate_m_s2) {
            return false;
        }

        const float measurement_variance =
            variance < 0.0F ? config_.gravity_measurement_variance : variance;
        if (!std::isfinite(measurement_variance) || measurement_variance <= 0.0F) {
            return false;
        }

        // H_theta = [predicted specific-force direction]x (rank two).
        float h[3U][kErrorStateSize]{};
        h[0U][1U] = -predicted_direction.z;
        h[0U][2U] = predicted_direction.y;
        h[1U][0U] = predicted_direction.z;
        h[1U][2U] = -predicted_direction.x;
        h[2U][0U] = -predicted_direction.y;
        h[2U][1U] = predicted_direction.x;
        const float innovation[3U]{residual.x, residual.y, residual.z};
        return kalman_update_3(h, innovation, measurement_variance);
    }

    [[nodiscard]] bool zero_gyro_update(
        const math::Vector3f measured_gyro_rad_s,
        const float variance,
        const bool stationary) noexcept
    {
        if (!stationary || !measured_gyro_rad_s.is_finite() ||
            !std::isfinite(variance) || variance <= 0.0F ||
            measured_gyro_rad_s.norm() > 0.15F) {
            return false;
        }
        const float measurement[3U]{
            measured_gyro_rad_s.x, measured_gyro_rad_s.y, measured_gyro_rad_s.z};
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            ErrorVector h{};
            h[5U + axis] = 1.0F;
            const float innovation = measurement[axis] - state_.gyro_bias[axis];
            if (!kalman_update_scalar(h, innovation, variance)) return false;
        }
        return true;
    }

    [[nodiscard]] bool update_baro(
        const float z_down_m,
        const float variance_m2) noexcept
    {
        if (!std::isfinite(z_down_m) || !std::isfinite(variance_m2) ||
            variance_m2 <= 0.0F) {
            return false;
        }
        ErrorVector h{};
        h[4U] = 1.0F;
        h[9U] = 1.0F;
        const float innovation = z_down_m - (state_.z_down + state_.baro_offset);
        return kalman_update_scalar(h, innovation, variance_m2);
    }

    /** @brief Fuses a relative vertical-position measurement without changing barometer offset. */
    [[nodiscard]] bool update_height_down(
        const float z_down_m,
        const float variance_m2) noexcept
    {
        if (!std::isfinite(z_down_m) || !std::isfinite(variance_m2) ||
            variance_m2 <= 0.0F) {
            return false;
        }
        ErrorVector h{};
        h[4U] = 1.0F;
        const float innovation = z_down_m - state_.z_down;
        return kalman_update_scalar(h, innovation, variance_m2);
    }

    [[nodiscard]] bool covariance_is_finite_positive() const noexcept
    {
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            const float diagonal = covariance_[index(row, row)];
            if (!std::isfinite(diagonal) || diagonal <= 0.0F) return false;
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                const float value = covariance_[index(row, column)];
                if (!std::isfinite(value) ||
                    std::fabs(value - covariance_[index(column, row)]) > 1.0e-3F) {
                    return false;
                }
            }
        }
        return true;
    }

    void reset() noexcept
    {
        state_ = State{};
        covariance_.fill(0.0F);
        for (std::size_t i = 0U; i < kErrorStateSize; ++i) {
            covariance_[index(i, i)] = initial_variance(i);
        }
    }

private:
    [[nodiscard]] static constexpr std::size_t index(
        const std::size_t row, const std::size_t column) noexcept
    {
        return row * kErrorStateSize + column;
    }

    [[nodiscard]] static math::Vector3f rotate_body_to_ned(
        const std::array<float, 4U>& q, const math::Vector3f& value) noexcept
    {
        const math::Vector3f vector{q[1U], q[2U], q[3U]};
        const math::Vector3f twice_cross = 2.0F * vector.cross(value);
        return value + q[0U] * twice_cross + vector.cross(twice_cross);
    }

    [[nodiscard]] static math::Vector3f rotate_ned_to_body(
        const std::array<float, 4U>& q, const math::Vector3f& value) noexcept
    {
        const std::array<float, 4U> conjugate{q[0U], -q[1U], -q[2U], -q[3U]};
        return rotate_body_to_ned(conjugate, value);
    }

    [[nodiscard]] static std::array<float, 4U> quaternion_multiply(
        const std::array<float, 4U>& lhs,
        const std::array<float, 4U>& rhs) noexcept
    {
        return {
            lhs[0U] * rhs[0U] - lhs[1U] * rhs[1U] -
                lhs[2U] * rhs[2U] - lhs[3U] * rhs[3U],
            lhs[0U] * rhs[1U] + lhs[1U] * rhs[0U] +
                lhs[2U] * rhs[3U] - lhs[3U] * rhs[2U],
            lhs[0U] * rhs[2U] - lhs[1U] * rhs[3U] +
                lhs[2U] * rhs[0U] + lhs[3U] * rhs[1U],
            lhs[0U] * rhs[3U] + lhs[1U] * rhs[2U] -
                lhs[2U] * rhs[1U] + lhs[3U] * rhs[0U]
        };
    }

    [[nodiscard]] static std::array<float, 4U> quaternion_from_rotation_vector(
        const math::Vector3f& angle) noexcept
    {
        const float magnitude = angle.norm();
        if (magnitude < 1.0e-7F) {
            return {1.0F, 0.5F * angle.x, 0.5F * angle.y, 0.5F * angle.z};
        }
        const float half = 0.5F * magnitude;
        const float scale = std::sin(half) / magnitude;
        return {std::cos(half), angle.x * scale, angle.y * scale, angle.z * scale};
    }

    [[nodiscard]] static bool normalize_quaternion(
        std::array<float, 4U>& quaternion) noexcept
    {
        float norm_squared = 0.0F;
        for (const float value : quaternion) {
            if (!std::isfinite(value)) return false;
            norm_squared += value * value;
        }
        const float norm = std::sqrt(norm_squared);
        if (!std::isfinite(norm) || norm < 1.0e-9F) return false;
        for (float& value : quaternion) value /= norm;
        return true;
    }

    [[nodiscard]] static bool finite_state(const State& state) noexcept
    {
        for (const float value : state.q) if (!std::isfinite(value)) return false;
        for (const float value : state.gyro_bias) if (!std::isfinite(value)) return false;
        return std::isfinite(state.z_down) && std::isfinite(state.vz_down) &&
               std::isfinite(state.accel_z_bias) && std::isfinite(state.baro_offset);
    }

    [[nodiscard]] float initial_variance(const std::size_t i) const noexcept
    {
        switch (i) {
        case 0U: case 1U: case 2U: return 0.25F;
        case 3U: return 1.0F;
        case 4U: return 4.0F;
        case 5U: case 6U: case 7U: return 0.04F;
        case 8U: return 0.25F;
        case 9U: return 4.0F;
        default: return 1.0F;
        }
    }

    void propagate_covariance(
        const CovarianceMatrix& transition,
        const float dt_s,
        CovarianceMatrix& output) const noexcept
    {
        CovarianceMatrix fp{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                for (std::size_t k = 0U; k < kErrorStateSize; ++k) {
                    fp[index(row, column)] +=
                        transition[index(row, k)] * covariance_[index(k, column)];
                }
            }
        }
        output.fill(0.0F);
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                for (std::size_t k = 0U; k < kErrorStateSize; ++k) {
                    output[index(row, column)] +=
                        fp[index(row, k)] * transition[index(column, k)];
                }
            }
        }

        const float gyro_q =
            config_.gyro_noise_rad_s_sqrt_hz *
            config_.gyro_noise_rad_s_sqrt_hz * dt_s;
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            output[index(axis, axis)] += gyro_q;
            output[index(5U + axis, 5U + axis)] +=
                config_.gyro_bias_random_walk *
                config_.gyro_bias_random_walk * dt_s;
        }

        const float accel_q =
            config_.accel_noise_m_s2_sqrt_hz *
            config_.accel_noise_m_s2_sqrt_hz;
        const float dt2 = dt_s * dt_s;
        const float dt3 = dt2 * dt_s;
        output[index(3U, 3U)] += accel_q * dt_s;
        output[index(3U, 4U)] += 0.5F * accel_q * dt2;
        output[index(4U, 3U)] += 0.5F * accel_q * dt2;
        output[index(4U, 4U)] += accel_q * dt3 / 3.0F;
        output[index(8U, 8U)] +=
            config_.accel_bias_random_walk *
            config_.accel_bias_random_walk * dt_s;
        output[index(9U, 9U)] +=
            config_.barometer_offset_random_walk *
            config_.barometer_offset_random_walk * dt_s;
    }

    [[nodiscard]] bool stabilize_covariance(CovarianceMatrix& matrix) const noexcept
    {
        if (!config_.valid()) return false;
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = row; column < kErrorStateSize; ++column) {
                const float a = matrix[index(row, column)];
                const float b = matrix[index(column, row)];
                if (!std::isfinite(a) || !std::isfinite(b)) return false;
                const float symmetric = 0.5F * (a + b);
                matrix[index(row, column)] = symmetric;
                matrix[index(column, row)] = symmetric;
            }
        }
        for (std::size_t i = 0U; i < kErrorStateSize; ++i) {
            float& diagonal = matrix[index(i, i)];
            if (!std::isfinite(diagonal)) return false;
            diagonal = std::clamp(
                diagonal, config_.minimum_covariance, config_.maximum_covariance);
        }
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = row + 1U; column < kErrorStateSize; ++column) {
                float& value = matrix[index(row, column)];
                const float limit = 0.999F * std::sqrt(
                    matrix[index(row, row)] * matrix[index(column, column)]);
                value = std::clamp(value, -limit, limit);
                matrix[index(column, row)] = value;
            }
        }
        return true;
    }

    [[nodiscard]] bool apply_error(State& candidate, const ErrorVector& error) const noexcept
    {
        const math::Vector3f attitude_error{error[0U], error[1U], error[2U]};
        if (!attitude_error.is_finite() || attitude_error.norm() > 0.75F) return false;
        candidate.q = quaternion_multiply(
            candidate.q, quaternion_from_rotation_vector(attitude_error));
        candidate.vz_down += error[3U];
        candidate.z_down += error[4U];
        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            candidate.gyro_bias[axis] += error[5U + axis];
        }
        candidate.accel_z_bias += error[8U];
        candidate.baro_offset += error[9U];
        return normalize_quaternion(candidate.q) && finite_state(candidate);
    }

    [[nodiscard]] bool kalman_update_scalar(
        const ErrorVector& observation,
        const float innovation,
        const float variance) noexcept
    {
        if (!std::isfinite(innovation) || !std::isfinite(variance) ||
            variance <= 0.0F) return false;

        ErrorVector p_h{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                p_h[row] += covariance_[index(row, column)] * observation[column];
            }
        }
        float innovation_variance = variance;
        for (std::size_t i = 0U; i < kErrorStateSize; ++i) {
            innovation_variance += observation[i] * p_h[i];
        }
        if (!std::isfinite(innovation_variance) ||
            innovation_variance <= config_.minimum_covariance) return false;

        ErrorVector gain{};
        ErrorVector error{};
        for (std::size_t i = 0U; i < kErrorStateSize; ++i) {
            gain[i] = p_h[i] / innovation_variance;
            error[i] = gain[i] * innovation;
        }

        CovarianceMatrix a{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                a[index(row, column)] =
                    (row == column ? 1.0F : 0.0F) - gain[row] * observation[column];
            }
        }
        CovarianceMatrix ap{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                for (std::size_t k = 0U; k < kErrorStateSize; ++k) {
                    ap[index(row, column)] +=
                        a[index(row, k)] * covariance_[index(k, column)];
                }
            }
        }
        CovarianceMatrix next_covariance{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                for (std::size_t k = 0U; k < kErrorStateSize; ++k) {
                    next_covariance[index(row, column)] +=
                        ap[index(row, k)] * a[index(column, k)];
                }
                next_covariance[index(row, column)] +=
                    gain[row] * variance * gain[column];
            }
        }

        State next_state = state_;
        if (!apply_error(next_state, error) ||
            !stabilize_covariance(next_covariance)) return false;
        state_ = next_state;
        covariance_ = next_covariance;
        return true;
    }

    [[nodiscard]] static bool invert_3x3(
        const float matrix[3U][3U], float inverse[3U][3U]) noexcept
    {
        const float a = matrix[0U][0U], b = matrix[0U][1U], c = matrix[0U][2U];
        const float d = matrix[1U][0U], e = matrix[1U][1U], f = matrix[1U][2U];
        const float g = matrix[2U][0U], h = matrix[2U][1U], i = matrix[2U][2U];
        const float determinant =
            a * (e * i - f * h) - b * (d * i - f * g) +
            c * (d * h - e * g);
        if (!std::isfinite(determinant) || determinant <= 1.0e-12F) return false;
        const float reciprocal = 1.0F / determinant;
        inverse[0U][0U] = (e * i - f * h) * reciprocal;
        inverse[0U][1U] = (c * h - b * i) * reciprocal;
        inverse[0U][2U] = (b * f - c * e) * reciprocal;
        inverse[1U][0U] = (f * g - d * i) * reciprocal;
        inverse[1U][1U] = (a * i - c * g) * reciprocal;
        inverse[1U][2U] = (c * d - a * f) * reciprocal;
        inverse[2U][0U] = (d * h - e * g) * reciprocal;
        inverse[2U][1U] = (b * g - a * h) * reciprocal;
        inverse[2U][2U] = (a * e - b * d) * reciprocal;
        for (std::size_t row = 0U; row < 3U; ++row) {
            for (std::size_t column = 0U; column < 3U; ++column) {
                if (!std::isfinite(inverse[row][column])) return false;
            }
        }
        return true;
    }

    [[nodiscard]] bool kalman_update_3(
        const float observation[3U][kErrorStateSize],
        const float innovation[3U],
        const float variance) noexcept
    {
        float p_ht[kErrorStateSize][3U]{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t measurement = 0U; measurement < 3U; ++measurement) {
                for (std::size_t k = 0U; k < kErrorStateSize; ++k) {
                    p_ht[row][measurement] +=
                        covariance_[index(row, k)] * observation[measurement][k];
                }
            }
        }

        float s[3U][3U]{};
        for (std::size_t row = 0U; row < 3U; ++row) {
            for (std::size_t column = 0U; column < 3U; ++column) {
                for (std::size_t k = 0U; k < kErrorStateSize; ++k) {
                    s[row][column] += observation[row][k] * p_ht[k][column];
                }
            }
            s[row][row] += variance;
        }
        float s_inverse[3U][3U]{};
        if (!invert_3x3(s, s_inverse)) return false;

        float gain[kErrorStateSize][3U]{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < 3U; ++column) {
                for (std::size_t k = 0U; k < 3U; ++k) {
                    gain[row][column] += p_ht[row][k] * s_inverse[k][column];
                }
            }
        }

        ErrorVector error{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t measurement = 0U; measurement < 3U; ++measurement) {
                error[row] += gain[row][measurement] * innovation[measurement];
            }
        }

        CovarianceMatrix a{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                float kh = 0.0F;
                for (std::size_t measurement = 0U; measurement < 3U; ++measurement) {
                    kh += gain[row][measurement] * observation[measurement][column];
                }
                a[index(row, column)] =
                    (row == column ? 1.0F : 0.0F) - kh;
            }
        }

        CovarianceMatrix ap{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                for (std::size_t k = 0U; k < kErrorStateSize; ++k) {
                    ap[index(row, column)] +=
                        a[index(row, k)] * covariance_[index(k, column)];
                }
            }
        }

        CovarianceMatrix next_covariance{};
        for (std::size_t row = 0U; row < kErrorStateSize; ++row) {
            for (std::size_t column = 0U; column < kErrorStateSize; ++column) {
                for (std::size_t k = 0U; k < kErrorStateSize; ++k) {
                    next_covariance[index(row, column)] +=
                        ap[index(row, k)] * a[index(column, k)];
                }
                for (std::size_t measurement = 0U; measurement < 3U; ++measurement) {
                    next_covariance[index(row, column)] +=
                        gain[row][measurement] * variance * gain[column][measurement];
                }
            }
        }

        State next_state = state_;
        if (!apply_error(next_state, error) ||
            !stabilize_covariance(next_covariance)) return false;
        state_ = next_state;
        covariance_ = next_covariance;
        return true;
    }

    EkfConfig config_{};
    State state_{};
    CovarianceMatrix covariance_{};
};

} // namespace shahbaz::modules::ekf
