/** @file PID.hpp @brief Finite-safe scalar PID and three-axis rate control. */
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "shahbaz/math/Vector.hpp"
namespace shahbaz::pid {
class PID final {
public:
    struct Config { float kp{0},ki{0},kd{0},derivative_tau_s{0},integral_min{-1},integral_max{1},output_min{-1},output_max{1}; };
    PID() noexcept = default;
    explicit PID(Config c) noexcept:config_(c){}
    void reset() noexcept {integral_=0;filtered_derivative_=0;previous_measurement_=0;initialized_=false;}
    [[nodiscard]] float update(float setpoint,float measurement,float dt_s) noexcept
    {
        if(!std::isfinite(setpoint)||!std::isfinite(measurement)||!std::isfinite(dt_s)||dt_s<=0)return output_;
        float derivative=0;
        if(initialized_){const float raw=(measurement-previous_measurement_)/dt_s;const float alpha=config_.derivative_tau_s<=0?1.0F:dt_s/(config_.derivative_tau_s+dt_s);filtered_derivative_+=alpha*(raw-filtered_derivative_);derivative=filtered_derivative_;}
        previous_measurement_=measurement;initialized_=true;const float error=setpoint-measurement;
        const float candidate=std::clamp(integral_+config_.ki*error*dt_s,config_.integral_min,config_.integral_max);
        const float unconstrained=config_.kp*error+candidate-config_.kd*derivative;
        const float bounded=std::clamp(unconstrained,config_.output_min,config_.output_max);
        if(unconstrained==bounded||((unconstrained>bounded)&&(error<0))||((unconstrained<bounded)&&(error>0)))integral_=candidate;
        output_=std::clamp(config_.kp*error+integral_-config_.kd*derivative,config_.output_min,config_.output_max);return output_;
    }
    [[nodiscard]] float integral() const noexcept{return integral_;}
private:Config config_;float integral_{0},filtered_derivative_{0},previous_measurement_{0},output_{0};bool initialized_{false};
};
struct RateConfig final { shahbaz::math::Vector3f kp{0,0,0},ki{0,0,0},kd{0,0,0},kff{0,0,0}; float max_rate_error{5.0F}; float max_torque{1.0F}; };
struct Saturation final { std::array<bool,3> positive{},negative{}; };
class RateControl final {
public:
    explicit RateControl(RateConfig c={}) noexcept:config_(c){}
    void resetIntegral() noexcept {integral_={};}
    [[nodiscard]] shahbaz::math::Vector3f integral() const noexcept{return integral_;}
    [[nodiscard]] shahbaz::math::Vector3f update(shahbaz::math::Vector3f sp,shahbaz::math::Vector3f rate,shahbaz::math::Vector3f derivative,float dt,bool landed,const Saturation& sat={}) noexcept
    {
        if(!sp.is_finite()||!rate.is_finite()||!derivative.is_finite()||!std::isfinite(dt)||dt<=0){return {};}
        if(landed){resetIntegral();}
        const float s[3]{sp.x,sp.y,sp.z},r[3]{rate.x,rate.y,rate.z},d[3]{derivative.x,derivative.y,derivative.z};
        const float kp[3]{config_.kp.x,config_.kp.y,config_.kp.z},ki[3]{config_.ki.x,config_.ki.y,config_.ki.z},kd[3]{config_.kd.x,config_.kd.y,config_.kd.z},ff[3]{config_.kff.x,config_.kff.y,config_.kff.z};float i[3]{integral_.x,integral_.y,integral_.z},out[3]{};
        for(unsigned a=0;a<3U;++a){const float error=s[a]-r[a];const float factor=std::clamp(1.0F-std::fabs(error)/config_.max_rate_error,0.0F,1.0F);const float inc=ki[a]*error*dt*factor;if(!landed&&!((sat.positive[a]&&inc>0)||(sat.negative[a]&&inc<0)))i[a]+=inc;i[a]=std::clamp(i[a],-config_.max_torque,config_.max_torque);out[a]=std::clamp(kp[a]*error+i[a]-kd[a]*d[a]+ff[a]*s[a],-config_.max_torque,config_.max_torque);}
        integral_={i[0],i[1],i[2]};return {out[0],out[1],out[2]};
    }
private:RateConfig config_;shahbaz::math::Vector3f integral_{};
};
} // namespace shahbaz::pid
