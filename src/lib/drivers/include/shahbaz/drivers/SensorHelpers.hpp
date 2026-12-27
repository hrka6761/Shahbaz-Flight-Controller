/** @file SensorHelpers.hpp @brief Raw sensor scaling and safe message publication helpers. */
#pragma once
#include <cmath>
#include <cstdint>
#include "messages.hpp"
namespace shahbaz::drivers {
class AccelHelper final {
public:
    explicit AccelHelper(float scale_m_s2_per_lsb) noexcept : scale_(scale_m_s2_per_lsb) {}
    [[nodiscard]] bool publish(const std::int16_t raw[3], std::uint64_t time_us, msg::SensorAccel& out) const noexcept
    { if(raw==nullptr||!std::isfinite(scale_)||scale_<=0.0F)return false; out.timestamp=time_us;out.timestamp_sample=time_us;for(unsigned i=0;i<3U;++i)out.xyz_m_s2[i]=static_cast<float>(raw[i])*scale_;out.valid=true;return true; }
private: float scale_;
};
class GyroHelper final {
public:
    explicit GyroHelper(float scale_rad_s_per_lsb) noexcept : scale_(scale_rad_s_per_lsb) {}
    [[nodiscard]] bool publish(const std::int16_t raw[3], std::uint64_t time_us, msg::SensorGyro& out) const noexcept
    { if(raw==nullptr||!std::isfinite(scale_)||scale_<=0.0F)return false; out.timestamp=time_us;out.timestamp_sample=time_us;for(unsigned i=0;i<3U;++i)out.xyz_rad_s[i]=static_cast<float>(raw[i])*scale_;out.valid=true;return true; }
private: float scale_;
};
} // namespace shahbaz::drivers
