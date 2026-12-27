/** @file EkfCore.hpp @brief Fixed-state attitude/vertical error-state estimator core. */
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "shahbaz/math/Vector.hpp"
namespace shahbaz::modules::ekf {
class EkfCore final{
public:
 static constexpr std::size_t kErrorStateSize=10U;
 struct State final{std::array<float,4> q{{1,0,0,0}};float z_down{0},vz_down{0};std::array<float,3> gyro_bias{};float accel_z_bias{0},baro_offset{0};};
 EkfCore()noexcept{covariance_.fill(1.0F);}
 [[nodiscard]] const State& state()const noexcept{return state_;}
 [[nodiscard]] const std::array<float,kErrorStateSize>& covariance()const noexcept{return covariance_;}
 [[nodiscard]] bool predict(math::Vector3f gyro,math::Vector3f accel,float dt)noexcept
 {if(!gyro.is_finite()||!accel.is_finite()||!std::isfinite(dt)||dt<=0||dt>0.1F)return false;gyro=gyro-math::Vector3f{state_.gyro_bias[0],state_.gyro_bias[1],state_.gyro_bias[2]};const float half=0.5F*dt;const auto q=state_.q;state_.q[0]+=(-q[1]*gyro.x-q[2]*gyro.y-q[3]*gyro.z)*half;state_.q[1]+=(q[0]*gyro.x+q[2]*gyro.z-q[3]*gyro.y)*half;state_.q[2]+=(q[0]*gyro.y-q[1]*gyro.z+q[3]*gyro.x)*half;state_.q[3]+=(q[0]*gyro.z+q[1]*gyro.y-q[2]*gyro.x)*half;normalize_q();const float qw=state_.q[0],qx=state_.q[1],qy=state_.q[2],qz=state_.q[3];const float down=(2*(qx*qz-qw*qy))*accel.x+(2*(qy*qz+qw*qx))*accel.y+(1-2*(qx*qx+qy*qy))*accel.z+9.80665F-state_.accel_z_bias;state_.z_down+=state_.vz_down*dt+0.5F*down*dt*dt;state_.vz_down+=down*dt;for(float& p:covariance_)p=std::fmin(1.0e6F,p+dt*1.0e-3F);return finite_state();}
 [[nodiscard]] bool update_baro(float z_down,float variance)noexcept{if(!std::isfinite(z_down)||!std::isfinite(variance)||variance<=0)return false;const float innovation=z_down+state_.baro_offset-state_.z_down;const float denom=covariance_[4]+variance;if(!std::isfinite(denom)||denom<=0)return false;const float gain=covariance_[4]/denom;state_.z_down+=gain*innovation;covariance_[4]=std::clamp((1-gain)*covariance_[4],1.0e-9F,1.0e6F);return finite_state();}
 [[nodiscard]] bool zero_gyro_update(math::Vector3f measured,float variance)noexcept{if(!measured.is_finite()||!std::isfinite(variance)||variance<=0)return false;const float m[3]{measured.x,measured.y,measured.z};for(unsigned i=0;i<3;++i){const auto idx=5U+i;const float k=covariance_[idx]/(covariance_[idx]+variance);state_.gyro_bias[i]+=k*(m[i]-state_.gyro_bias[i]);covariance_[idx]=std::clamp((1-k)*covariance_[idx],1.0e-9F,1.0e6F);}return finite_state();}
 void reset()noexcept{state_=State{};covariance_.fill(1.0F);}
private:void normalize_q()noexcept{float n=0;for(float v:state_.q)n+=v*v;n=std::sqrt(n);if(!std::isfinite(n)||n<1e-9F){state_.q={1,0,0,0};return;}for(float& v:state_.q)v/=n;}[[nodiscard]]bool finite_state()const noexcept{for(float v:state_.q)if(!std::isfinite(v))return false;return std::isfinite(state_.z_down)&&std::isfinite(state_.vz_down)&&std::isfinite(state_.accel_z_bias)&&std::isfinite(state_.baro_offset);}State state_{};std::array<float,kErrorStateSize>covariance_{};
};
} // namespace shahbaz::modules::ekf
