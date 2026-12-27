/** @file HealthChecks.hpp @brief Explicit arm prerequisites and failure bitmask. */
#pragma once
#include <cstdint>
#include "messages.hpp"
namespace shahbaz::modules::commander {
enum HealthFailure:std::uint16_t{NoFailure=0,ImuInvalid=1U<<0,BarometerInvalid=1U<<1,TofInvalid=1U<<2,AttitudeInvalid=1U<<3,VerticalEstimateInvalid=1U<<4,LinkUnauthenticated=1U<<5,HeartbeatMissing=1U<<6,StaleData=1U<<7};
struct HealthResult final{std::uint16_t failures{0};[[nodiscard]]bool can_arm()const noexcept{return failures==0;}};
struct HealthInputs final{msg::SensorCombined imu{};msg::VehicleAirData air{};msg::DistanceSensor tof{};msg::VehicleAttitude attitude{};msg::VehicleLocalPosition position{};msg::LinkStatus link{};};
class HealthChecks final{public:explicit HealthChecks(std::uint64_t max_age=250000U)noexcept:max_age_(max_age){}[[nodiscard]]HealthResult evaluate(const HealthInputs&i,std::uint64_t now)const noexcept{HealthResult r{};check(i.imu.valid,i.imu.timestamp_sample,now,ImuInvalid,r);check(i.air.valid,i.air.timestamp_sample,now,BarometerInvalid,r);check(i.tof.valid,i.tof.timestamp_sample,now,TofInvalid,r);check(i.attitude.valid,i.attitude.timestamp_sample,now,AttitudeInvalid,r);if(!i.position.z_valid||!i.position.vz_valid)r.failures|=VerticalEstimateInvalid;else check(true,i.position.timestamp_sample,now,VerticalEstimateInvalid,r);if(!i.link.valid||!i.link.connected)r.failures|=LinkUnauthenticated;if(!i.link.heartbeat_valid)r.failures|=HeartbeatMissing;return r;}private:void check(bool valid,std::uint64_t stamp,std::uint64_t now,HealthFailure failure,HealthResult&r)const noexcept{if(!valid)r.failures|=failure;else if(now<stamp||now-stamp>max_age_)r.failures|=StaleData;}std::uint64_t max_age_;};
} // namespace shahbaz::modules::commander
