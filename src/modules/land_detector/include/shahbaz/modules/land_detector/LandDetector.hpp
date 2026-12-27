/** @file LandDetector.hpp @brief Time-hysteresis ground, landed and freefall classifier. */
#pragma once
#include <cmath>
#include "messages.hpp"
namespace shahbaz::modules::land_detector {
struct Config final{float max_abs_vz{0.15F},max_thrust_contact{0.10F},max_thrust_landed{0.05F},max_rate{0.08F},near_ground_m{0.25F},freefall_accel_m_s2{1.0F};std::uint64_t contact_us{100000},maybe_landed_us{500000},landed_us{1000000},freefall_us{100000},contact_without_tof_us{500000},max_age_us{250000};};
struct Input final{std::uint64_t timestamp_sample{0};float vz_m_s{0},thrust{0},rate_norm{0},accel_norm{9.8F},hagl_m{0};bool valid{false},tof_valid{false};};
class MulticopterLandDetector final{
public:explicit MulticopterLandDetector(Config c={})noexcept:config_(c){}
 [[nodiscard]] msg::VehicleLandDetected update(const Input& in,std::uint64_t now)noexcept{msg::VehicleLandDetected out{};out.timestamp=now;out.timestamp_sample=in.timestamp_sample;if(!in.valid||now<in.timestamp_sample||now-in.timestamp_sample>config_.max_age_us){reset();return out;}out.valid=true;const bool near=!in.tof_valid||(std::isfinite(in.hagl_m)&&in.hagl_m<=config_.near_ground_m);const bool contact_cond=std::isfinite(in.vz_m_s)&&std::isfinite(in.thrust)&&std::fabs(in.vz_m_s)<config_.max_abs_vz&&in.thrust<config_.max_thrust_contact&&near;out.ground_contact=held(contact_cond,now,contact_since_,in.tof_valid?config_.contact_us:config_.contact_without_tof_us);const bool maybe=out.ground_contact&&std::isfinite(in.rate_norm)&&in.rate_norm<config_.max_rate&&in.thrust<config_.max_thrust_landed;out.maybe_landed=held(maybe,now,maybe_since_,config_.maybe_landed_us);out.landed=out.maybe_landed&&landed_since_!=0U&&now-landed_since_>=config_.landed_us;if(out.maybe_landed&&landed_since_==0U)landed_since_=now;if(!out.maybe_landed)landed_since_=0U;const bool falling=std::isfinite(in.accel_norm)&&in.accel_norm<config_.freefall_accel_m_s2;out.freefall=held(falling,now,freefall_since_,config_.freefall_us);return out;}
 void reset()noexcept{contact_since_=maybe_since_=landed_since_=freefall_since_=0U;}
private:static bool held(bool condition,std::uint64_t now,std::uint64_t& since,std::uint64_t duration)noexcept{if(!condition){since=0;return false;}if(since==0)since=now==0?1:now;return now>=since&&now-since>=duration;}
 Config config_;std::uint64_t contact_since_{0},maybe_since_{0},landed_since_{0},freefall_since_{0};
};
} // namespace shahbaz::modules::land_detector
