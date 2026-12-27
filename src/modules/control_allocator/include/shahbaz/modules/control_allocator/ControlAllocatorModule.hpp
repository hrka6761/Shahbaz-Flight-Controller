/** @file ControlAllocatorModule.hpp @brief Typed input validation, motor slew limiting and status output. */
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "messages.hpp"
#include "shahbaz/control_allocation/Allocator.hpp"
namespace shahbaz::modules::control_allocator {
class ControlAllocatorModule final{
public:ControlAllocatorModule(const control_allocation::QuadAllocator& allocator,float slew_per_s=10.0F,std::uint64_t max_age=20000U)noexcept:allocator_(allocator),slew_(slew_per_s),max_age_(max_age){}
 [[nodiscard]]bool update(const msg::VehicleTorqueSetpoint& torque,const msg::VehicleThrustSetpoint& thrust,std::uint64_t now,float dt,msg::ActuatorMotors& motors,msg::ControlAllocatorStatus& status)noexcept{motors=msg::ActuatorMotors{};status=msg::ControlAllocatorStatus{};if(!torque.valid||!thrust.valid||now<torque.timestamp_sample||now< thrust.timestamp_sample||now-torque.timestamp_sample>max_age_||now-thrust.timestamp_sample>max_age_||!std::isfinite(dt)||dt<=0||!std::isfinite(slew_)||slew_<=0)return false;for(unsigned i=0;i<3;++i)if(!std::isfinite(torque.xyz[i])||!std::isfinite(thrust.xyz[i]))return false;control_allocation::ControlDemand d{torque.xyz[0],torque.xyz[1],torque.xyz[2],-thrust.xyz[2]};auto result=allocator_.allocate(d);if(!result.valid)return false;const float max_step=slew_*dt;for(unsigned i=0;i<4;++i){const float target=std::clamp(result.motor[i],0.0F,1.0F);const float value=initialized_?std::clamp(target,previous_[i]-max_step,previous_[i]+max_step):target;previous_[i]=value;motors.control[i]=value;}initialized_=true;motors.timestamp=now;motors.timestamp_sample=std::min(torque.timestamp_sample,thrust.timestamp_sample);motors.valid_mask=0x0F;motors.valid=true;status.timestamp=now;status.timestamp_sample=motors.timestamp_sample;status.saturation_flags=(result.saturation_positive[0]||result.saturation_negative[0]?1U:0U)|(result.saturation_positive[1]||result.saturation_negative[1]?2U:0U)|(result.saturation_positive[2]||result.saturation_negative[2]?4U:0U)|(result.saturation_positive[3]||result.saturation_negative[3]?8U:0U);status.limiting_scale=result.yaw_scale;status.achieved_thrust=d.thrust;status.valid=true;return true;}
private:const control_allocation::QuadAllocator& allocator_;float slew_;std::uint64_t max_age_;std::array<float,4>previous_{};bool initialized_{false};
};
} // namespace shahbaz::modules::control_allocator
