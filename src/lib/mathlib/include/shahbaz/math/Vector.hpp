/**
 * @file Vector.hpp
 * @brief Fixed-size single-precision vectors used by flight calculations.
 */

#pragma once

#include <cmath>

namespace shahbaz::math {

/** @brief Two-dimensional float vector with value semantics and no heap use. */
struct Vector2f final {
    float x{0.0F};
    float y{0.0F};

    [[nodiscard]] constexpr Vector2f operator+(const Vector2f& rhs) const noexcept { return {x + rhs.x, y + rhs.y}; }
    [[nodiscard]] constexpr Vector2f operator-(const Vector2f& rhs) const noexcept { return {x - rhs.x, y - rhs.y}; }
    [[nodiscard]] constexpr Vector2f operator*(const float scale) const noexcept { return {x * scale, y * scale}; }
    [[nodiscard]] constexpr float dot(const Vector2f& rhs) const noexcept { return x * rhs.x + y * rhs.y; }
    [[nodiscard]] float norm() const noexcept { return std::sqrt(dot(*this)); }
    [[nodiscard]] bool is_finite() const noexcept { return std::isfinite(x) && std::isfinite(y); }
};

/** @brief Three-dimensional float vector; components follow the caller's documented frame. */
struct Vector3f final {
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};

    [[nodiscard]] constexpr Vector3f operator+(const Vector3f& rhs) const noexcept
    {
        return {x + rhs.x, y + rhs.y, z + rhs.z};
    }
    [[nodiscard]] constexpr Vector3f operator-(const Vector3f& rhs) const noexcept
    {
        return {x - rhs.x, y - rhs.y, z - rhs.z};
    }
    [[nodiscard]] constexpr Vector3f operator-() const noexcept { return {-x, -y, -z}; }
    [[nodiscard]] constexpr Vector3f operator*(const float scale) const noexcept
    {
        return {x * scale, y * scale, z * scale};
    }
    [[nodiscard]] constexpr Vector3f operator/(const float scale) const noexcept
    {
        return {x / scale, y / scale, z / scale};
    }
    constexpr Vector3f& operator+=(const Vector3f& rhs) noexcept
    {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }
    [[nodiscard]] constexpr float dot(const Vector3f& rhs) const noexcept
    {
        return x * rhs.x + y * rhs.y + z * rhs.z;
    }
    [[nodiscard]] constexpr Vector3f cross(const Vector3f& rhs) const noexcept
    {
        return {y * rhs.z - z * rhs.y, z * rhs.x - x * rhs.z, x * rhs.y - y * rhs.x};
    }
    [[nodiscard]] float norm() const noexcept { return std::sqrt(dot(*this)); }
    [[nodiscard]] bool is_finite() const noexcept
    {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }
    [[nodiscard]] bool normalize(const float epsilon = 1.0e-12F) noexcept
    {
        const float length = norm();
        if (!std::isfinite(length) || length <= epsilon) {
            x = 0.0F;
            y = 0.0F;
            z = 0.0F;
            return false;
        }
        *this = *this / length;
        return true;
    }
};

[[nodiscard]] constexpr inline Vector2f operator*(const float scale, const Vector2f& vector) noexcept
{
    return vector * scale;
}
[[nodiscard]] constexpr inline Vector3f operator*(const float scale, const Vector3f& vector) noexcept
{
    return vector * scale;
}

} // namespace shahbaz::math
