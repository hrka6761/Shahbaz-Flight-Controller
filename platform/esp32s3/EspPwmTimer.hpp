/**
 * @file EspPwmTimer.hpp
 * @brief ESP32-S3 LEDC implementation of the bounded PWM timer contract.
 */
#pragma once

#include <array>
#include <cstdint>

#include "shahbaz/platform/pwm_timer.hpp"

namespace shahbaz::esp32s3 {

/**
 * @brief Four GPIO-mapped LEDC channels sharing one hardware timer.
 *
 * The backend deliberately accepts frequency and pulse limits from the caller.
 * It does not choose ESC calibration values or enable outputs by itself.
 */
class EspPwmTimer final : public platform::PwmTimer {
public:
    static constexpr std::array<std::uint8_t, 4U> kSupportedGpio{{4U, 5U, 6U, 7U}};

    EspPwmTimer() = default;
    ~EspPwmTimer() override;

    EspPwmTimer(const EspPwmTimer&) = delete;
    EspPwmTimer& operator=(const EspPwmTimer&) = delete;

    platform::PwmStatus configure_channel(
        std::uint8_t channel,
        std::uint32_t frequency_hz,
        std::uint16_t min_pulse_us,
        std::uint16_t max_pulse_us) noexcept override;

    platform::PwmStatus set_pulse_width(
        std::uint8_t channel, std::uint16_t pulse_us) noexcept override;

    platform::PwmStatus disable_channel(std::uint8_t channel) noexcept override;

    [[nodiscard]] bool initialized() const noexcept { return timer_configured_; }
    [[nodiscard]] std::uint32_t frequency_hz() const noexcept { return frequency_hz_; }

private:
    [[nodiscard]] static bool channel_index(
        std::uint8_t gpio, std::size_t& index) noexcept;

    static constexpr std::uint8_t kDutyResolutionBits = 14U;
    static constexpr std::uint32_t kDutyScale = 1U << kDutyResolutionBits;

    std::array<bool, 4U> configured_{};
    std::array<std::uint16_t, 4U> min_pulse_us_{};
    std::array<std::uint16_t, 4U> max_pulse_us_{};
    std::uint32_t frequency_hz_{0U};
    bool timer_configured_{false};
};

} // namespace shahbaz::esp32s3
