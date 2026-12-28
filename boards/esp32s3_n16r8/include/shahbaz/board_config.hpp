/**
 * @file board_config.hpp
 * @brief Compile-time pin, sensor and airframe mapping for the Shahbaz ESP32-S3 target.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace shahbaz::board {

/** @brief GPIO assignments from the Shahbaz hardware wiring document. */
struct Pins final {
    static constexpr std::uint8_t kEsc1 = 4U;
    static constexpr std::uint8_t kEsc2 = 5U;
    static constexpr std::uint8_t kEsc3 = 6U;
    static constexpr std::uint8_t kEsc4 = 7U;
    static constexpr std::uint8_t kI2cSda = 8U;
    static constexpr std::uint8_t kI2cScl = 9U;
    static constexpr std::uint8_t kLedGreen = 10U;
    static constexpr std::uint8_t kLedRed = 11U;
    static constexpr std::uint8_t kImuInterrupt = 12U;
    static constexpr std::uint8_t kVl53l0xXshut = 13U;
};

/** @brief Default 7-bit I2C addresses; verify module straps on the physical board. */
struct I2cAddress final {
    static constexpr std::uint8_t kMpu6050 = 0x68U;
    static constexpr std::uint8_t kMs5611 = 0x77U;
    static constexpr std::uint8_t kVl53l0x = 0x29U;
    static constexpr std::uint8_t kSht30 = 0x44U;
};

enum class MotorPosition : std::uint8_t { FrontLeft, FrontRight, RearLeft, RearRight };
enum class RotationDirection : std::uint8_t { Clockwise, CounterClockwise };

/** @brief Quad-X motor numbering and spin target; verify rotation on the bench without propellers. */
struct Motor final {
    MotorPosition position;
    std::uint8_t gpio;
    RotationDirection direction;
};

inline constexpr std::array<Motor, 4U> kMotors{{
    {MotorPosition::FrontLeft, Pins::kEsc1, RotationDirection::Clockwise},
    {MotorPosition::FrontRight, Pins::kEsc2, RotationDirection::CounterClockwise},
    {MotorPosition::RearLeft, Pins::kEsc3, RotationDirection::CounterClockwise},
    {MotorPosition::RearRight, Pins::kEsc4, RotationDirection::Clockwise},
}};

/** @brief Installed MPU6050 orientation: level, components upward, +X toward vehicle front. */
struct ImuMount final {
    static constexpr bool kLevel = true;
    static constexpr bool kComponentsUp = true;
    static constexpr bool kPositiveXForward = true;
};

/** @brief All assigned GPIOs, including the optional VL53L0X XSHUT pin. */
inline constexpr std::array<std::uint8_t, 10U> kAssignedGpios{{
    Pins::kEsc1, Pins::kEsc2, Pins::kEsc3, Pins::kEsc4,
    Pins::kI2cSda, Pins::kI2cScl, Pins::kLedGreen, Pins::kLedRed,
    Pins::kImuInterrupt, Pins::kVl53l0xXshut,
}};

/** @brief Checks that board assignments do not alias one another. */
[[nodiscard]] constexpr bool assigned_gpios_are_unique() noexcept
{
    for (std::size_t i = 0U; i < kAssignedGpios.size(); ++i) {
        for (std::size_t j = i + 1U; j < kAssignedGpios.size(); ++j) {
            if (kAssignedGpios[i] == kAssignedGpios[j]) {
                return false;
            }
        }
    }
    return true;
}

static_assert(assigned_gpios_are_unique(), "Board GPIO assignments must be unique");
static_assert(kMotors.size() == 4U, "Quad-X must define exactly four motors");
static_assert(Pins::kI2cSda == 8U && Pins::kI2cScl == 9U, "I2C pin map mismatch");

} // namespace shahbaz::board
