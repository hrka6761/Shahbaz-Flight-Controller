/** @file LedController.hpp @brief Fake-clock-friendly red/green status LED policy. */
#pragma once
#include "messages.hpp"
#include "shahbaz/platform/gpio.hpp"
namespace shahbaz::drivers {
class LedController final {
public:
    static constexpr std::uint64_t kBlinkPeriodUs=500000U;
    LedController(platform::Gpio& gpio,std::uint8_t green_pin=10U,std::uint8_t red_pin=11U) noexcept:gpio_(gpio),green_(green_pin),red_(red_pin){}
    [[nodiscard]] platform::GpioStatus init() noexcept { auto a=gpio_.configure(green_,platform::GpioDirection::Output);if(a!=platform::GpioStatus::Ok)return a;return gpio_.configure(red_,platform::GpioDirection::Output); }
    [[nodiscard]] platform::GpioStatus update(const msg::LedControl& c,std::uint64_t now_us) noexcept
    { const bool green=c.valid&&c.green_on;const bool red=c.valid&&c.red_blink&&((now_us/kBlinkPeriodUs)%2U==0U);auto a=gpio_.write(green_,green);if(a!=platform::GpioStatus::Ok)return a;return gpio_.write(red_,red); }
private: platform::Gpio& gpio_;std::uint8_t green_,red_;
};
} // namespace shahbaz::drivers
