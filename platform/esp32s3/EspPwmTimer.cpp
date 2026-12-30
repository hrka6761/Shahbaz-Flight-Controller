/**
 * @file EspPwmTimer.cpp
 * @brief ESP32-S3 LEDC bounded pulse generation.
 */
#include "EspPwmTimer.hpp"

#include <cstddef>
#include <cstdint>

#include "driver/ledc.h"
#include "esp_err.h"

namespace shahbaz::esp32s3 {
namespace {

[[nodiscard]] ledc_channel_t ledc_channel(const std::size_t index) noexcept
{
    return static_cast<ledc_channel_t>(
        static_cast<std::uint8_t>(LEDC_CHANNEL_0) + static_cast<std::uint8_t>(index));
}

} // namespace

EspPwmTimer::~EspPwmTimer()
{
    for (std::size_t i = 0U; i < configured_.size(); ++i) {
        if (configured_[i]) {
            (void)ledc_stop(LEDC_LOW_SPEED_MODE, ledc_channel(i), 0U);
            configured_[i] = false;
        }
    }
}

bool EspPwmTimer::channel_index(
    const std::uint8_t gpio, std::size_t& index) noexcept
{
    for (std::size_t i = 0U; i < kSupportedGpio.size(); ++i) {
        if (kSupportedGpio[i] == gpio) {
            index = i;
            return true;
        }
    }
    return false;
}

platform::PwmStatus EspPwmTimer::configure_channel(
    const std::uint8_t channel,
    const std::uint32_t frequency_hz,
    const std::uint16_t min_pulse_us,
    const std::uint16_t max_pulse_us) noexcept
{
    std::size_t index = 0U;
    if (!channel_index(channel, index) || frequency_hz == 0U ||
        min_pulse_us == 0U || min_pulse_us > max_pulse_us) {
        return platform::PwmStatus::InvalidChannel;
    }
    // A pulse must fit strictly inside one PWM period; reject impossible bounds
    // before configuring the hardware timer/channel.
    if (static_cast<std::uint64_t>(max_pulse_us) * frequency_hz >= 1000000ULL) {
        return platform::PwmStatus::OutOfRange;
    }

    if (timer_configured_ && frequency_hz_ != frequency_hz) {
        return platform::PwmStatus::HardwareError;
    }

    if (!timer_configured_) {
        ledc_timer_config_t timer{};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = LEDC_TIMER_14_BIT;
        timer.timer_num = LEDC_TIMER_0;
        timer.freq_hz = frequency_hz;
        timer.clk_cfg = LEDC_AUTO_CLK;
        if (ledc_timer_config(&timer) != ESP_OK) {
            return platform::PwmStatus::HardwareError;
        }
        frequency_hz_ = frequency_hz;
        timer_configured_ = true;
    }

    ledc_channel_config_t config{};
    config.gpio_num = channel;
    config.speed_mode = LEDC_LOW_SPEED_MODE;
    config.channel = ledc_channel(index);
    config.intr_type = LEDC_INTR_DISABLE;
    config.timer_sel = LEDC_TIMER_0;
    config.duty = 0U;
    config.hpoint = 0U;
    if (ledc_channel_config(&config) != ESP_OK) {
        return platform::PwmStatus::HardwareError;
    }

    configured_[index] = true;
    min_pulse_us_[index] = min_pulse_us;
    max_pulse_us_[index] = max_pulse_us;
    return platform::PwmStatus::Ok;
}

platform::PwmStatus EspPwmTimer::set_pulse_width(
    const std::uint8_t channel, const std::uint16_t pulse_us) noexcept
{
    std::size_t index = 0U;
    if (!channel_index(channel, index)) {
        return platform::PwmStatus::InvalidChannel;
    }
    if (!timer_configured_ || !configured_[index]) {
        return platform::PwmStatus::NotInitialized;
    }
    if (pulse_us < min_pulse_us_[index] || pulse_us > max_pulse_us_[index]) {
        return platform::PwmStatus::OutOfRange;
    }

    const std::uint64_t scaled =
        static_cast<std::uint64_t>(pulse_us) * frequency_hz_ * kDutyScale;
    const std::uint64_t duty = scaled / 1000000ULL;
    if (duty >= kDutyScale) {
        return platform::PwmStatus::OutOfRange;
    }

    const ledc_channel_t output_channel = ledc_channel(index);
    if (ledc_set_duty(
            LEDC_LOW_SPEED_MODE, output_channel, static_cast<std::uint32_t>(duty)) != ESP_OK ||
        ledc_update_duty(LEDC_LOW_SPEED_MODE, output_channel) != ESP_OK) {
        return platform::PwmStatus::HardwareError;
    }
    return platform::PwmStatus::Ok;
}

platform::PwmStatus EspPwmTimer::disable_channel(
    const std::uint8_t channel) noexcept
{
    std::size_t index = 0U;
    if (!channel_index(channel, index)) {
        return platform::PwmStatus::InvalidChannel;
    }
    if (!configured_[index]) {
        return platform::PwmStatus::NotInitialized;
    }
    const esp_err_t result = ledc_stop(
        LEDC_LOW_SPEED_MODE, ledc_channel(index), 0U);
    if (result != ESP_OK) {
        // Preserve the configured state so a caller can retry the stop instead
        // of losing the only software handle to a channel that may still run.
        return platform::PwmStatus::HardwareError;
    }
    configured_[index] = false;
    return platform::PwmStatus::Ok;
}

} // namespace shahbaz::esp32s3
