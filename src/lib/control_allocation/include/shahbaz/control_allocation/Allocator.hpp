/** @file Allocator.hpp @brief Configurable quad motor mixer and sequential desaturation. */
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
namespace shahbaz::control_allocation {
struct ControlDemand final {float roll{0},pitch{0},yaw{0},thrust{0};};
struct AllocationMatrix final {std::array<std::array<float,3>,4> axis{{{{1,-1,1}},{{-1,-1,-1}},{{1,1,-1}},{{-1,1,1}}}};};
struct AllocationResult final {std::array<float,4> motor{};std::array<bool,4> saturation_positive{},saturation_negative{};float yaw_scale{1};bool valid{false};};
class QuadAllocator final {
public:
    explicit QuadAllocator(AllocationMatrix matrix={}) noexcept:matrix_(matrix){}
    [[nodiscard]] AllocationResult allocate(ControlDemand d) const noexcept
    {
        AllocationResult result{};if(!std::isfinite(d.roll)||!std::isfinite(d.pitch)||!std::isfinite(d.yaw)||!std::isfinite(d.thrust))return result;
        std::array<float,4> rp{},yaw{};float min_rp=0,max_rp=0;
        for(unsigned i=0;i<4U;++i){const auto& a=matrix_.axis[i];rp[i]=a[0]*d.roll+a[1]*d.pitch;yaw[i]=a[2]*d.yaw;min_rp=std::min(min_rp,rp[i]);max_rp=std::max(max_rp,rp[i]);}
        const float span=max_rp-min_rp;const bool rp_limited=span>1.0F;if(rp_limited){const float scale=1.0F/span;for(float& v:rp)v*=scale;min_rp*=scale;max_rp*=scale;}
        const float collective=std::clamp(d.thrust,-min_rp,1.0F-max_rp);const bool thrust_limited=collective!=d.thrust;
        float scale_yaw=1.0F;
        for(unsigned i=0;i<4U;++i){if(yaw[i]>0)scale_yaw=std::min(scale_yaw,(1.0F-collective-rp[i])/yaw[i]);else if(yaw[i]<0)scale_yaw=std::min(scale_yaw,(0.0F-collective-rp[i])/yaw[i]);}
        scale_yaw=std::clamp(scale_yaw,0.0F,1.0F);result.yaw_scale=scale_yaw;
        for(unsigned i=0;i<4U;++i){const float raw=collective+rp[i]+scale_yaw*yaw[i];result.motor[i]=std::clamp(raw,0.0F,1.0F);}
        result.saturation_positive[0]=rp_limited&&d.roll>0;result.saturation_negative[0]=rp_limited&&d.roll<0;
        result.saturation_positive[1]=rp_limited&&d.pitch>0;result.saturation_negative[1]=rp_limited&&d.pitch<0;
        result.saturation_positive[2]=scale_yaw<1.0F&&d.yaw>0;result.saturation_negative[2]=scale_yaw<1.0F&&d.yaw<0;
        result.saturation_positive[3]=thrust_limited&&d.thrust>collective;result.saturation_negative[3]=thrust_limited&&d.thrust<collective;
        result.valid=true;return result;
    }
private:AllocationMatrix matrix_;
};
} // namespace shahbaz::control_allocation
