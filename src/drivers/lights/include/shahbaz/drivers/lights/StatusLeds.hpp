/**
 * @file StatusLeds.hpp
 * @brief Two-state link LEDs on GPIO10/11; no arming or fault patterns.
 */

#pragma once

#include <cstdint>

#include "shahbaz/drivers/LedController.hpp"

namespace shahbaz::drivers::lights {

/**
 * @brief Displays only the validity of the link and its heartbeat.
 *
 * Valid link and heartbeat: green steady, red off.
 * Either invalid: green off, red blinking (500 ms on / 500 ms off).
 */
class StatusLeds final {
public:
    static constexpr std::uint64_t kRedBlinkHalfPeriodUs =
        LedController::kBlinkHalfPeriodUs;

    explicit StatusLeds(platform::Gpio& gpio) noexcept
        : controller_(gpio, 10U, 11U)
    {
    }

    /** @brief Configures GPIO10/11 and drives both LEDs off during boot. */
    [[nodiscard]] platform::GpioStatus init() noexcept
    {
        return controller_.init();
    }

    /** @brief Updates LEDs using a monotonic timestamp in microseconds. */
    [[nodiscard]] platform::GpioStatus update(
        const bool link_valid,
        const bool heartbeat_valid,
        const std::uint64_t now_us) noexcept
    {
        msg::LedControl control{};
        control.valid = true;
        control.green_on = link_valid && heartbeat_valid;
        control.red_blink = !control.green_on;
        return update(control, now_us);
    }

    /** @brief Applies the authoritative Commander LED request. */
    [[nodiscard]] platform::GpioStatus update(
        const msg::LedControl& control,
        const std::uint64_t now_us) noexcept
    {
        return controller_.update(control, now_us);
    }

private:
    LedController controller_;
};

} // namespace shahbaz::drivers::lights
