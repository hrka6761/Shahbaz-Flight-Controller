/**
 * @file LedController.hpp
 * @brief Fake-clock-friendly red/green status LED policy.
 */

#pragma once

#include <cstdint>

#include "messages.hpp"
#include "shahbaz/platform/gpio.hpp"

namespace shahbaz::drivers {

/**
 * @brief Applies the two-LED link policy using a caller-supplied monotonic time.
 *
 * A red-link warning takes priority over a simultaneous green request. Invalid
 * control messages force both outputs off.
 */
class LedController final {
public:
    static constexpr std::uint64_t kBlinkPeriodUs = 500000U;

    explicit LedController(
        platform::Gpio& gpio,
        const std::uint8_t green_pin = 10U,
        const std::uint8_t red_pin = 11U) noexcept
        : gpio_(gpio), green_(green_pin), red_(red_pin)
    {
    }

    [[nodiscard]] platform::GpioStatus init() noexcept
    {
        const auto green_status =
            gpio_.configure(green_, platform::GpioDirection::Output);
        if (green_status != platform::GpioStatus::Ok) {
            return green_status;
        }
        return gpio_.configure(red_, platform::GpioDirection::Output);
    }

    [[nodiscard]] platform::GpioStatus update(
        const msg::LedControl& control,
        const std::uint64_t now_us) noexcept
    {
        const bool red_requested = control.valid && control.red_blink;
        const bool green =
            control.valid && control.green_on && !control.red_blink;
        const bool red =
            red_requested && ((now_us / kBlinkPeriodUs) % 2U == 0U);

        const auto green_status = gpio_.write(green_, green);
        if (green_status != platform::GpioStatus::Ok) {
            return green_status;
        }
        return gpio_.write(red_, red);
    }

private:
    platform::Gpio& gpio_;
    std::uint8_t green_;
    std::uint8_t red_;
};

} // namespace shahbaz::drivers
