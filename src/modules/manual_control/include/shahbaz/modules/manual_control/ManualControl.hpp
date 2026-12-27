/** @file ManualControl.hpp @brief Freshness, replay and conscious-takeover gate for stick input. */
#pragma once
#include <algorithm>
#include <cmath>
#include "messages.hpp"
namespace shahbaz::modules::manual_control {
struct Config final{float deadzone{0.05F},expo{0.3F},slew_per_s{4.0F};std::uint64_t timeout_us{250000},link_loss_latch_us{3000000};};
class ManualControl final{
public:explicit ManualControl(Config c={})noexcept:config_(c){}
 [[nodiscard]]bool process(const msg::ManualControlInput& in,const msg::LinkStatus& link,std::uint64_t now,msg::ManualControlSetpoint& out)noexcept{out=msg::ManualControlSetpoint{};if(!link.valid||!link.heartbeat_valid||!link.connected){if(link.valid&&link.comms_lost_ms*1000ULL>config_.link_loss_latch_us)awaiting_takeover_=true;return false;}if(in.timestamp_sample>now||now-in.timestamp_sample>config_.timeout_us||!in.valid||in.seq<=last_seq_)return false;if(awaiting_takeover_){if(!in.takeover_requested)return false;awaiting_takeover_=false;}if(!std::isfinite(in.roll)||!std::isfinite(in.pitch)||!std::isfinite(in.yaw)||!std::isfinite(in.throttle)||in.throttle<0||in.throttle>1)return false;const float dt=last_time_==0?0.02F:std::clamp((now-last_time_)*1e-6F,0.0F,0.1F);float values[3]{shape(in.roll),shape(in.pitch),shape(in.yaw)};float* prev[3]{&last_.roll,&last_.pitch,&last_.yaw};for(unsigned i=0;i<3;++i)*prev[i]=std::clamp(values[i],*prev[i]-config_.slew_per_s*dt,*prev[i]+config_.slew_per_s*dt);last_.timestamp=now;last_.timestamp_sample=in.timestamp_sample;last_.roll=*prev[0];last_.pitch=*prev[1];last_.yaw=*prev[2];last_.throttle=in.throttle;last_.seq=in.seq;last_.valid=true;last_seq_=in.seq;last_time_=now;out=last_;return true;}
 [[nodiscard]]bool awaiting_takeover()const noexcept{return awaiting_takeover_;}
private:float shape(float v)const noexcept{const float a=std::fabs(v);if(a<=config_.deadzone)return 0;const float x=std::clamp((a-config_.deadzone)/(1.0F-config_.deadzone),0.0F,1.0F);return std::copysign((1-config_.expo)*x+config_.expo*x*x*x,v);}Config config_;msg::ManualControlSetpoint last_{};std::uint32_t last_seq_{0};std::uint64_t last_time_{0};bool awaiting_takeover_{false};
};
} // namespace shahbaz::modules::manual_control
