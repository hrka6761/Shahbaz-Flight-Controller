/**
 * @file Quaternion.hpp
 * @brief Scalar-first unit quaternions and direction cosine matrix conversions.
 */

#pragma once

#include <algorithm>
#include <cmath>

#include "shahbaz/math/Matrix.hpp"
#include "shahbaz/math/Vector.hpp"
#include "shahbaz/math/math.hpp"

namespace shahbaz::math {

struct Quatf;

/** @brief 3x3 body/world rotation matrix using the same ZYX Euler convention as Quatf. */
class Dcmf final : public Matrix3f {
public:
    [[nodiscard]] static Dcmf from_quaternion(const Quatf& quaternion) noexcept;
};

/** @brief Scalar-first quaternion (w,x,y,z), representing a ZYX roll-pitch-yaw rotation. */
struct Quatf final {
    float w{1.0F};
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};

    [[nodiscard]] constexpr Quatf operator*(const Quatf& rhs) const noexcept
    {
        return {
            w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z,
            w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y,
            w * rhs.y - x * rhs.z + y * rhs.w + z * rhs.x,
            w * rhs.z + x * rhs.y - y * rhs.x + z * rhs.w,
        };
    }
    [[nodiscard]] constexpr Quatf conjugate() const noexcept { return {w, -x, -y, -z}; }
    [[nodiscard]] constexpr float norm_squared() const noexcept { return w * w + x * x + y * y + z * z; }
    [[nodiscard]] bool is_finite() const noexcept
    {
        return std::isfinite(w) && std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }

    /** @brief Normalizes in place; zero/non-finite input becomes identity and returns false. */
    [[nodiscard]] bool normalize(const float epsilon = 1.0e-12F) noexcept
    {
        const float squared = norm_squared();
        if (!std::isfinite(squared) || squared <= epsilon * epsilon) {
            *this = Quatf{};
            return false;
        }
        const float inverse_norm = 1.0F / std::sqrt(squared);
        w *= inverse_norm;
        x *= inverse_norm;
        y *= inverse_norm;
        z *= inverse_norm;
        return true;
    }

    /** @brief Creates a unit quaternion from roll, pitch and yaw radians (ZYX order). */
    [[nodiscard]] static Quatf from_euler(const float roll_rad, const float pitch_rad, const float yaw_rad) noexcept
    {
        const float half_roll = 0.5F * roll_rad;
        const float half_pitch = 0.5F * pitch_rad;
        const float half_yaw = 0.5F * yaw_rad;
        const float cr = std::cos(half_roll);
        const float sr = std::sin(half_roll);
        const float cp = std::cos(half_pitch);
        const float sp = std::sin(half_pitch);
        const float cy = std::cos(half_yaw);
        const float sy = std::sin(half_yaw);
        Quatf result{
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        };
        (void)result.normalize();
        return result;
    }

    /** @brief Converts to roll, pitch, yaw radians with stable pitch extraction near gimbal lock. */
    [[nodiscard]] Vector3f to_euler() const noexcept
    {
        Quatf unit = *this;
        if (!unit.normalize()) {
            return {};
        }
        const float roll = std::atan2(
            2.0F * (unit.w * unit.x + unit.y * unit.z),
            1.0F - 2.0F * (unit.x * unit.x + unit.y * unit.y));
        // Derive cos(pitch) from the first DCM column rather than sqrt(1-sin²).
        // The latter loses precision close to ±90° because of cancellation.
        const float sin_pitch = 2.0F * (unit.w * unit.y - unit.z * unit.x);
        const float cos_pitch_x = 1.0F - 2.0F * (unit.y * unit.y + unit.z * unit.z);
        const float cos_pitch_y = 2.0F * (unit.x * unit.y + unit.z * unit.w);
        const float cos_pitch = std::hypot(cos_pitch_x, cos_pitch_y);
        const float pitch = std::atan2(sin_pitch, cos_pitch);
        const float yaw = std::atan2(
            2.0F * (unit.w * unit.z + unit.x * unit.y),
            1.0F - 2.0F * (unit.y * unit.y + unit.z * unit.z));
        return {roll, pitch, yaw};
    }

    /** @brief Rotates a vector using this quaternion; invalid quaternion returns the input unchanged. */
    [[nodiscard]] Vector3f rotate(const Vector3f& vector) const noexcept
    {
        Quatf unit = *this;
        if (!unit.normalize() || !vector.is_finite()) {
            return vector;
        }
        const Quatf pure_vector{0.0F, vector.x, vector.y, vector.z};
        const Quatf rotated = unit * pure_vector * unit.conjugate();
        return {rotated.x, rotated.y, rotated.z};
    }

    /** @brief Builds a normalized quaternion from a rotation matrix using stable diagonal branches. */
    [[nodiscard]] static Quatf from_dcm(const Dcmf& dcm) noexcept
    {
        const float m00 = dcm(0U, 0U);
        const float m11 = dcm(1U, 1U);
        const float m22 = dcm(2U, 2U);
        Quatf result{};
        const float trace = m00 + m11 + m22;
        if (trace > 0.0F) {
            const float scale = 2.0F * std::sqrt(std::max(0.0F, trace + 1.0F));
            if (scale <= 1.0e-12F) {
                return {};
            }
            result = {0.25F * scale,
                      (dcm(2U, 1U) - dcm(1U, 2U)) / scale,
                      (dcm(0U, 2U) - dcm(2U, 0U)) / scale,
                      (dcm(1U, 0U) - dcm(0U, 1U)) / scale};
        } else if (m00 > m11 && m00 > m22) {
            const float scale = 2.0F * std::sqrt(std::max(0.0F, 1.0F + m00 - m11 - m22));
            if (scale <= 1.0e-12F) {
                return {};
            }
            result = {(dcm(2U, 1U) - dcm(1U, 2U)) / scale,
                      0.25F * scale,
                      (dcm(0U, 1U) + dcm(1U, 0U)) / scale,
                      (dcm(0U, 2U) + dcm(2U, 0U)) / scale};
        } else if (m11 > m22) {
            const float scale = 2.0F * std::sqrt(std::max(0.0F, 1.0F + m11 - m00 - m22));
            if (scale <= 1.0e-12F) {
                return {};
            }
            result = {(dcm(0U, 2U) - dcm(2U, 0U)) / scale,
                      (dcm(0U, 1U) + dcm(1U, 0U)) / scale,
                      0.25F * scale,
                      (dcm(1U, 2U) + dcm(2U, 1U)) / scale};
        } else {
            const float scale = 2.0F * std::sqrt(std::max(0.0F, 1.0F + m22 - m00 - m11));
            if (scale <= 1.0e-12F) {
                return {};
            }
            result = {(dcm(1U, 0U) - dcm(0U, 1U)) / scale,
                      (dcm(0U, 2U) + dcm(2U, 0U)) / scale,
                      (dcm(1U, 2U) + dcm(2U, 1U)) / scale,
                      0.25F * scale};
        }
        (void)result.normalize();
        return result;
    }
};

inline Dcmf Dcmf::from_quaternion(const Quatf& quaternion) noexcept
{
    Quatf q = quaternion;
    (void)q.normalize();
    Dcmf result{};
    result(0U, 0U) = 1.0F - 2.0F * (q.y * q.y + q.z * q.z);
    result(0U, 1U) = 2.0F * (q.x * q.y - q.z * q.w);
    result(0U, 2U) = 2.0F * (q.x * q.z + q.y * q.w);
    result(1U, 0U) = 2.0F * (q.x * q.y + q.z * q.w);
    result(1U, 1U) = 1.0F - 2.0F * (q.x * q.x + q.z * q.z);
    result(1U, 2U) = 2.0F * (q.y * q.z - q.x * q.w);
    result(2U, 0U) = 2.0F * (q.x * q.z - q.y * q.w);
    result(2U, 1U) = 2.0F * (q.y * q.z + q.x * q.w);
    result(2U, 2U) = 1.0F - 2.0F * (q.x * q.x + q.y * q.y);
    return result;
}

} // namespace shahbaz::math
