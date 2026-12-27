/** @file PwmOut.hpp @brief Four-channel ESC output gate with explicit pulse configuration. */
#pragma once
#include <array>
#include <cmath>
#include "messages.hpp"
#include "shahbaz/platform/pwm_timer.hpp"
namespace shahbaz::drivers::pwm_out {
enum class Status:std::uint8_t{Ok,InvalidConfig,NotInitialized,Disarmed,Lockdown,InvalidCommand,Stale,HardwareError};
struct Config final{std::uint32_t frequency_hz{0};std::uint16_t min_us{0},idle_us{0},max_us{0},disarmed_us{0};std::uint64_t max_age_us{0};};
class PwmOut final{
public:
 static constexpr std::array<std::uint8_t,4> kGpio{{4,5,6,7}};
 PwmOut(platform::PwmTimer& pwm,Config config)noexcept:pwm_(pwm),config_(config){}
 [[nodiscard]] Status init()noexcept{if(config_.frequency_hz==0||config_.min_us==0||config_.min_us>config_.idle_us||config_.idle_us>config_.max_us||config_.disarmed_us<config_.min_us||config_.disarmed_us>config_.max_us||config_.max_age_us==0)return Status::InvalidConfig;for(std::uint8_t c=0;c<4;++c){if(pwm_.configure_channel(kGpio[c],config_.frequency_hz,config_.min_us,config_.max_us)!=platform::PwmStatus::Ok)return Status::HardwareError;if(pwm_.set_pulse_width(kGpio[c],config_.disarmed_us)!=platform::PwmStatus::Ok)return Status::HardwareError;}initialized_=true;return Status::Ok;}
 [[nodiscard]] Status update(const msg::ActuatorMotors& motors,const msg::ActuatorArmed& armed,std::uint64_t now)noexcept{if(!initialized_)return Status::NotInitialized;if(!armed.valid||!armed.armed)return disarm_or(Status::Disarmed);if(armed.lockdown||armed.force_failsafe||armed.manual_lockdown)return disarm_or(Status::Lockdown);if(!motors.valid||(motors.valid_mask&0x0FU)!=0x0FU)return disarm_or(Status::InvalidCommand);if(now<motors.timestamp_sample||now-motors.timestamp_sample>config_.max_age_us)return disarm_or(Status::Stale);for(float c:motors.control)if(!std::isfinite(c)||c<0.0F||c>1.0F)return disarm_or(Status::InvalidCommand);for(std::uint8_t i=0;i<4;++i){const auto pulse=static_cast<std::uint16_t>(config_.idle_us+motors.control[i]*(config_.max_us-config_.idle_us));if(pwm_.set_pulse_width(kGpio[i],pulse)!=platform::PwmStatus::Ok)return Status::HardwareError;}return Status::Ok;}
private:[[nodiscard]] Status disarm_or(Status reason)noexcept{return write_all(config_.disarmed_us)==Status::Ok?reason:Status::HardwareError;}[[nodiscard]] Status write_all(std::uint16_t p)noexcept{Status result=Status::Ok;for(auto pin:kGpio)if(pwm_.set_pulse_width(pin,p)!=platform::PwmStatus::Ok)result=Status::HardwareError;return result;}platform::PwmTimer& pwm_;Config config_;bool initialized_{false};
};
} // namespace shahbaz::drivers::pwm_out
