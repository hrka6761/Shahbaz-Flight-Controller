/**
 * @file pwm_timer.hpp
 * @brief PWM actuator output contract; pulse width is in microseconds.
 */

#pragma once

#include <cstdint>

namespace shahbaz::platform {

enum class PwmStatus : std::uint8_t { Ok, InvalidChannel, OutOfRange, NotInitialized, HardwareError };

/** @brief Configures and writes a bounded PWM pulse without allocating memory. */
class PwmTimer {
public:
    virtual ~PwmTimer() = default;
    virtual PwmStatus configure_channel(
        std::uint8_t channel,
        std::uint32_t frequency_hz,
        std::uint16_t min_pulse_us,
        std::uint16_t max_pulse_us) noexcept = 0;
    virtual PwmStatus set_pulse_width(std::uint8_t channel, std::uint16_t pulse_us) noexcept = 0;
    virtual PwmStatus disable_channel(std::uint8_t channel) noexcept = 0;
};

} // namespace shahbaz::platform
