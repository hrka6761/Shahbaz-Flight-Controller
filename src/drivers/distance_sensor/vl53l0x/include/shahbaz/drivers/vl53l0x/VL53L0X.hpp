/** @file VL53L0X.hpp @brief Version-neutral range result validation and optional XSHUT. */
#pragma once
#include <cstdint>
#include "messages.hpp"
#include "shahbaz/platform/gpio.hpp"
namespace shahbaz::drivers::vl53l0x {
enum class Status:std::uint8_t{Ok,InvalidStatus,OutOfRange,Stale,InvalidQuality,GpioError};
class VL53L0X final{
public:
    explicit VL53L0X(platform::Gpio* gpio=nullptr,std::uint8_t xshut_pin=13U)noexcept:gpio_(gpio),pin_(xshut_pin){}
    [[nodiscard]] Status set_shutdown(bool released)noexcept{if(gpio_==nullptr)return Status::GpioError;if(!configured_){if(gpio_->configure(pin_,platform::GpioDirection::Output)!=platform::GpioStatus::Ok)return Status::GpioError;configured_=true;}return gpio_->write(pin_,released)==platform::GpioStatus::Ok?Status::Ok:Status::GpioError;}
    [[nodiscard]] static Status make_message(std::uint8_t range_status,std::uint16_t millimetres,std::uint16_t min_mm,std::uint16_t max_mm,std::uint8_t quality,std::uint64_t sample_time,std::uint64_t now,std::uint64_t max_age,msg::DistanceSensor& out)noexcept
    {out=msg::DistanceSensor{};if(range_status!=0U)return Status::InvalidStatus;if(quality==0U||quality>100U)return Status::InvalidQuality;if(min_mm==0U||max_mm<=min_mm||millimetres<min_mm||millimetres>max_mm)return Status::OutOfRange;if(now<sample_time||now-sample_time>max_age)return Status::Stale;out.timestamp=now;out.timestamp_sample=sample_time;out.current_distance_m=millimetres*0.001F;out.min_distance_m=min_mm*0.001F;out.max_distance_m=max_mm*0.001F;out.signal_quality=quality;out.valid=true;return Status::Ok;}
private:platform::Gpio* gpio_;std::uint8_t pin_;bool configured_{false};
};
} // namespace shahbaz::drivers::vl53l0x
