/** @file StatusLeds.hpp @brief Two-state link LEDs; no arming/fault patterns. */
#pragma once
#include "shahbaz/drivers/LedController.hpp"
namespace shahbaz::drivers::lights {
class StatusLeds final {
public:
 static constexpr std::uint64_t kRedBlinkHalfPeriodUs=500000U;
 explicit StatusLeds(platform::Gpio& gpio)noexcept:gpio_(gpio),controller_(gpio,10U,11U){}
 [[nodiscard]] platform::GpioStatus init()noexcept{return controller_.init();}
 [[nodiscard]] platform::GpioStatus update(bool link_valid,bool heartbeat_valid,std::uint64_t now_us)noexcept
 {msg::LedControl control{};control.valid=true;control.green_on=link_valid&&heartbeat_valid;control.red_blink=!control.green_on;return controller_.update(control,now_us);}
private:platform::Gpio& gpio_;LedController controller_;
};
} // namespace shahbaz::drivers::lights
