/** @file AttitudeControl.hpp @brief Quaternion tilt-priority attitude controller with reference shaping. */
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "messages.hpp"
#include "shahbaz/math/Quaternion.hpp"
namespace shahbaz::modules::mc_att_control {
struct Config final{float kp{4.0F},yaw_weight{0.3F},rate_limit{3.0F},reference_frequency{8.0F},damping{1.0F};};
class AttitudeControl final{
public:explicit AttitudeControl(Config c={})noexcept:config_(c){}
 [[nodiscard]] bool update(const msg::VehicleAttitude& current,const msg::VehicleAttitudeSetpoint& target,float dt,std::uint64_t now,msg::VehicleRatesSetpoint& out)noexcept
 {out=msg::VehicleRatesSetpoint{};math::Quatf q{current.q[0],current.q[1],current.q[2],current.q[3]},goal{target.q_d[0],target.q_d[1],target.q_d[2],target.q_d[3]},reset{current.delta_q_reset[0],current.delta_q_reset[1],current.delta_q_reset[2],current.delta_q_reset[3]};if(!current.valid||!target.valid||!q.is_finite()||!goal.is_finite()||!reset.is_finite()||!std::isfinite(dt)||dt<=0||dt>0.1F||!q.normalize()||!goal.normalize())return false;if(!initialized_){reference_=q;initialized_=true;}if(reset.norm_squared()>0.5F&&std::fabs(reset.w-1.0F)>1e-5F){(void)reset.normalize();reference_=reset*reference_;(void)reference_.normalize();}
 math::Quatf re=goal*reference_.conjugate();canonical(re);const math::Vector3f e{2*re.x,2*re.y,2*re.z};const float wn=config_.reference_frequency;const math::Vector3f accel=e*(wn*wn)-reference_rate_*(2*config_.damping*wn);reference_rate_+=accel*dt;reference_rate_=limited(reference_rate_,config_.rate_limit);const float angle=reference_rate_.norm()*dt;if(angle>1e-8F){const float half=0.5F*angle;const float k=std::sin(half)/angle;math::Quatf dq{std::cos(half),reference_rate_.x*k,reference_rate_.y*k,reference_rate_.z*k};reference_=dq*reference_;(void)reference_.normalize();}
 math::Quatf err=reference_*q.conjugate();canonical(err);math::Vector3f rate{2*config_.kp*err.x,2*config_.kp*err.y,2*config_.kp*config_.yaw_weight*err.z};if(std::isfinite(target.yaw_sp_move_rate_rad_s))rate.z+=target.yaw_sp_move_rate_rad_s;rate=limited(rate,config_.rate_limit);out.timestamp=now;out.timestamp_sample=current.timestamp_sample;out.roll_rad_s=rate.x;out.pitch_rad_s=rate.y;out.yaw_rad_s=rate.z;out.valid=rate.is_finite();return out.valid;}
private:static void canonical(math::Quatf& q)noexcept{if(q.w<0){q.w=-q.w;q.x=-q.x;q.y=-q.y;q.z=-q.z;}}static math::Vector3f limited(math::Vector3f v,float limit)noexcept{const float n=v.norm();return n>limit&&n>0?v*(limit/n):v;}Config config_;math::Quatf reference_{};math::Vector3f reference_rate_{};bool initialized_{false};
};
} // namespace shahbaz::modules::mc_att_control
