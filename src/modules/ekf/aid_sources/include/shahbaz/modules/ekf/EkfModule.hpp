/** @file EkfModule.hpp @brief Configurable continuous barometer/ToF altitude fusion. */
#pragma once
#include <algorithm>
#include <cmath>
#include "messages.hpp"
#include "shahbaz/modules/ekf/EkfCore.hpp"
namespace shahbaz::modules::ekf {
struct FusionConfig final{float tof_full_weight_m{0.3F},tof_zero_weight_m{1.5F};std::uint64_t max_age_us{250000U};};
class EkfModule final{
public:
 explicit EkfModule(FusionConfig c={})noexcept:config_(c){}
 [[nodiscard]] float fuse_altitude(float baro_up,bool baro_valid,float tof_hagl,std::uint8_t quality,bool tof_valid)const noexcept
 {if(!baro_valid||!std::isfinite(baro_up))return NAN;if(!tof_valid||!std::isfinite(tof_hagl)||config_.tof_zero_weight_m<=config_.tof_full_weight_m||quality==0)return baro_up;const float x=std::clamp((config_.tof_zero_weight_m-tof_hagl)/(config_.tof_zero_weight_m-config_.tof_full_weight_m),0.0F,1.0F);const float smooth=x*x*(3.0F-2.0F*x);const float w=smooth*static_cast<float>(quality)/100.0F;return baro_up*(1.0F-w)+tof_hagl*w;}
 [[nodiscard]] bool update_position(const msg::VehicleAirData& baro,const msg::DistanceSensor& tof,std::uint64_t now,msg::VehicleLocalPosition& out)noexcept
 {out=msg::VehicleLocalPosition{};const bool bv=baro.valid&&now>=baro.timestamp_sample&&now-baro.timestamp_sample<=config_.max_age_us;const bool tv=tof.valid&&now>=tof.timestamp_sample&&now-tof.timestamp_sample<=config_.max_age_us;if(!bv)return false;const float fused=fuse_altitude(baro.baro_alt_rel_m,true,tof.current_distance_m,tof.signal_quality,tv);if(!std::isfinite(fused))return false;out.timestamp=now;out.timestamp_sample=baro.timestamp_sample;out.z_m=-fused;out.z_valid=true;out.hagl_valid=tv;out.hagl_m=tv?tof.current_distance_m:msg::kInvalidFloat;out.quality=tv?tof.signal_quality:50U;out.valid=true;return true;}
 [[nodiscard]] EkfCore& core()noexcept{return core_;}
private:FusionConfig config_;EkfCore core_{};
};
} // namespace shahbaz::modules::ekf
