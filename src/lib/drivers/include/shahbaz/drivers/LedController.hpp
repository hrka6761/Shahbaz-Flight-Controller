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
 * control messages force both outputs off. The red warning starts in the ON
 * phase whenever the warning becomes active.
 */
class LedController final {
public:
    /** @brief Duration of each red blink phase: 500 ms ON, then 500 ms OFF. */
    static constexpr std::uint64_t kBlinkHalfPeriodUs = 500000U;

    explicit LedController(
        platform::Gpio& gpio,
        const std::uint8_t green_pin = 10U,
        const std::uint8_t red_pin = 11U) noexcept
        : gpio_(gpio), green_(green_pin), red_(red_pin)
    {
    }

    /**
     * @brief Configures both outputs and establishes a known all-off boot state.
     *
     * A failed configuration or write is returned to the caller. The green
     * output is driven low if configuring the red output fails.
     */
    [[nodiscard]] platform::GpioStatus init() noexcept
    {
        const auto green_config =
            gpio_.configure(green_, platform::GpioDirection::Output);
        if (green_config != platform::GpioStatus::Ok) {
            return green_config;
        }

        const auto red_config =
            gpio_.configure(red_, platform::GpioDirection::Output);
        if (red_config != platform::GpioStatus::Ok) {
            (void)gpio_.write(green_, false);
            return red_config;
        }

        const auto green_off = gpio_.write(green_, false);
        const auto red_off = gpio_.write(red_, false);
        red_blink_active_ = false;
        red_blink_started_us_ = 0U;

        if (green_off != platform::GpioStatus::Ok) {
            return green_off;
        }
        return red_off;
    }

    /**
     * @brief Applies a status message using monotonic microseconds.
     *
     * Call periodically while a red warning is active so the blink continues.
     */
    [[nodiscard]] platform::GpioStatus update(
        const msg::LedControl& control,
        const std::uint64_t now_us) noexcept
    {
        const bool red_requested = control.valid && control.red_blink;
        const bool green =
            control.valid && control.green_on && !control.red_blink;

        if (!red_requested) {
            red_blink_active_ = false;
        } else if (!red_blink_active_ || now_us < red_blink_started_us_) {
            red_blink_active_ = true;
            red_blink_started_us_ = now_us;
        }

        const std::uint64_t red_elapsed_us =
            red_requested ? now_us - red_blink_started_us_ : 0U;
        const bool red =
            red_requested &&
            ((red_elapsed_us / kBlinkHalfPeriodUs) % 2U == 0U);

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
    bool red_blink_active_{false};
    std::uint64_t red_blink_started_us_{0U};
};

} // namespace shahbaz::drivers
