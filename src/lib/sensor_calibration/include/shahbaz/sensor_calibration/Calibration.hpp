/**
 * @file Calibration.hpp
 * @brief Static axis rotations and sensor bias/scale calibration.
 */
#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include "shahbaz/math/Vector.hpp"

namespace shahbaz::sensor_calibration {

enum class Rotation : std::uint8_t {
    R0, R1, R2, R3, R4, R5, R6, R7, R8, R9, R10, R11,
    R12, R13, R14, R15, R16, R17, R18, R19, R20, R21, R22, R23,
    // Sensor X points forward and the component side points upward.
    // In the vehicle FRD frame this is (x, -y, -z).
    BoardForwardXComponentsUp = 24
};

struct SignedPermutation final {
    std::array<std::uint8_t, 3> axis;
    std::array<std::int8_t, 3> sign;
};

// The 24 proper (determinant +1) signed permutations in three dimensions.
inline constexpr std::array<SignedPermutation, 24> kRotations{{
    {{0, 1, 2}, { 1,  1,  1}}, {{0, 1, 2}, { 1, -1, -1}},
    {{0, 1, 2}, {-1,  1, -1}}, {{0, 1, 2}, {-1, -1,  1}},
    {{0, 2, 1}, { 1,  1, -1}}, {{0, 2, 1}, { 1, -1,  1}},
    {{0, 2, 1}, {-1,  1,  1}}, {{0, 2, 1}, {-1, -1, -1}},
    {{1, 0, 2}, { 1,  1, -1}}, {{1, 0, 2}, { 1, -1,  1}},
    {{1, 0, 2}, {-1,  1,  1}}, {{1, 0, 2}, {-1, -1, -1}},
    {{1, 2, 0}, { 1,  1,  1}}, {{1, 2, 0}, { 1, -1, -1}},
    {{1, 2, 0}, {-1,  1, -1}}, {{1, 2, 0}, {-1, -1,  1}},
    {{2, 0, 1}, { 1,  1,  1}}, {{2, 0, 1}, { 1, -1, -1}},
    {{2, 0, 1}, {-1,  1, -1}}, {{2, 0, 1}, {-1, -1,  1}},
    {{2, 1, 0}, { 1,  1, -1}}, {{2, 1, 0}, { 1, -1,  1}},
    {{2, 1, 0}, {-1,  1,  1}}, {{2, 1, 0}, {-1, -1, -1}}
}};

[[nodiscard]] inline bool rotate(const shahbaz::math::Vector3f& vector,
                                 Rotation rotation,
                                 shahbaz::math::Vector3f& out) noexcept
{
    const auto index = static_cast<std::uint8_t>(rotation);
    if (index > 24U || !vector.is_finite()) {
        return false;
    }

    // The named board mounting is the second entry: (x, -y, -z).
    const auto& mapping = kRotations[index == 24U ? 1U : index];
    const float input[3]{vector.x, vector.y, vector.z};
    const shahbaz::math::Vector3f rotated{
        input[mapping.axis[0]] * mapping.sign[0],
        input[mapping.axis[1]] * mapping.sign[1],
        input[mapping.axis[2]] * mapping.sign[2]
    };
    if (!rotated.is_finite()) {
        return false;
    }

    out = rotated;
    return true;
}

class AccelerometerCalibration final {
public:
    explicit AccelerometerCalibration(
        Rotation rotation = Rotation::BoardForwardXComponentsUp) noexcept
        : rotation_(rotation)
    {
    }

    [[nodiscard]] bool configure(shahbaz::math::Vector3f offset,
                                 shahbaz::math::Vector3f scale) noexcept
    {
        if (!offset.is_finite() || !scale.is_finite() ||
            scale.x <= 0.0F || scale.y <= 0.0F || scale.z <= 0.0F) {
            return false;
        }
        offset_ = offset;
        scale_ = scale;
        return true;
    }

    [[nodiscard]] bool apply(shahbaz::math::Vector3f input,
                             shahbaz::math::Vector3f& out) const noexcept
    {
        if (!input.is_finite()) {
            return false;
        }

        const shahbaz::math::Vector3f calibrated{
            (input.x - offset_.x) * scale_.x,
            (input.y - offset_.y) * scale_.y,
            (input.z - offset_.z) * scale_.z
        };
        if (!calibrated.is_finite()) {
            return false;
        }
        return rotate(calibrated, rotation_, out);
    }

private:
    Rotation rotation_;
    shahbaz::math::Vector3f offset_{};
    shahbaz::math::Vector3f scale_{1.0F, 1.0F, 1.0F};
};

class GyroscopeCalibration final {
public:
    explicit GyroscopeCalibration(
        Rotation rotation = Rotation::BoardForwardXComponentsUp) noexcept
        : rotation_(rotation)
    {
    }

    [[nodiscard]] bool configure(shahbaz::math::Vector3f offset) noexcept
    {
        if (!offset.is_finite()) {
            return false;
        }
        offset_ = offset;
        return true;
    }

    [[nodiscard]] bool apply(shahbaz::math::Vector3f input,
                             shahbaz::math::Vector3f& out) const noexcept
    {
        if (!input.is_finite()) {
            return false;
        }

        const shahbaz::math::Vector3f calibrated = input - offset_;
        if (!calibrated.is_finite()) {
            return false;
        }
        return rotate(calibrated, rotation_, out);
    }

private:
    Rotation rotation_;
    shahbaz::math::Vector3f offset_{};
};

class BarometerCalibration final {
public:
    [[nodiscard]] bool set_reference_pressure(float pressure_pa) noexcept
    {
        if (!std::isfinite(pressure_pa) ||
            pressure_pa < 30000.0F || pressure_pa > 120000.0F) {
            return false;
        }
        reference_pa_ = pressure_pa;
        ready_ = true;
        return true;
    }

    [[nodiscard]] bool relative_altitude(float pressure_pa,
                                         float& altitude_m) const noexcept
    {
        if (!ready_ || !std::isfinite(pressure_pa) ||
            pressure_pa < 1000.0F || pressure_pa > 120000.0F) {
            return false;
        }

        const float calculated_altitude =
            44330.0F * (1.0F - std::pow(pressure_pa / reference_pa_, 0.19029496F));
        if (!std::isfinite(calculated_altitude)) {
            return false;
        }

        altitude_m = calculated_altitude;
        return true;
    }

private:
    float reference_pa_{101325.0F};
    bool ready_{false};
};

} // namespace shahbaz::sensor_calibration
