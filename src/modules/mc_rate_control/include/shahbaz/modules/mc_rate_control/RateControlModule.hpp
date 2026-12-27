/** @file RateControlModule.hpp @brief Typed-message wrapper around the pure rate controller. */
#pragma once
#include "messages.hpp"
#include "shahbaz/pid/PID.hpp"
namespace shahbaz::modules::mc_rate_control {
class RateControlModule final{
public:explicit RateControlModule(pid::RateConfig config)noexcept:controller_(config){}
 [[nodiscard]] bool update(const msg::SensorCombined& imu,const msg::VehicleRatesSetpoint& sp,const msg::VehicleLandDetected& land,const msg::ControlAllocatorStatus& allocation,std::uint64_t now,msg::VehicleTorqueSetpoint& out)noexcept
 {out=msg::VehicleTorqueSetpoint{};if(!imu.valid||!sp.valid||now<imu.timestamp_sample||now-imu.timestamp_sample>20000U||!std::isfinite(imu.gyro_integral_dt_s)||imu.gyro_integral_dt_s<=0||!std::isfinite(sp.roll_rad_s)||!std::isfinite(sp.pitch_rad_s)||!std::isfinite(sp.yaw_rad_s))return false;pid::Saturation sat{};const float err[3]{sp.roll_rad_s-imu.gyro_rad[0],sp.pitch_rad_s-imu.gyro_rad[1],sp.yaw_rad_s-imu.gyro_rad[2]};if(allocation.valid)for(unsigned i=0;i<3;++i){const bool limited=(allocation.saturation_flags&(1U<<i))!=0;sat.positive[i]=limited&&err[i]>0;sat.negative[i]=limited&&err[i]<0;}const auto torque=controller_.update({sp.roll_rad_s,sp.pitch_rad_s,sp.yaw_rad_s},{imu.gyro_rad[0],imu.gyro_rad[1],imu.gyro_rad[2]},derivative(imu),imu.gyro_integral_dt_s,land.valid&&land.landed,sat);out.timestamp=now;out.timestamp_sample=imu.timestamp_sample;out.xyz[0]=torque.x;out.xyz[1]=torque.y;out.xyz[2]=torque.z;out.valid=true;return true;}
 void reset()noexcept{controller_.resetIntegral();previous_={};previous_time_=0;}
private:math::Vector3f derivative(const msg::SensorCombined& imu)noexcept{math::Vector3f current{imu.gyro_rad[0],imu.gyro_rad[1],imu.gyro_rad[2]},d{};if(previous_time_!=0&&imu.timestamp_sample>previous_time_){const float dt=(imu.timestamp_sample-previous_time_)*1e-6F;d=(current-previous_)/dt;}previous_=current;previous_time_=imu.timestamp_sample;return d;}pid::RateControl controller_;math::Vector3f previous_{};std::uint64_t previous_time_{0};
};
} // namespace shahbaz::modules::mc_rate_control
