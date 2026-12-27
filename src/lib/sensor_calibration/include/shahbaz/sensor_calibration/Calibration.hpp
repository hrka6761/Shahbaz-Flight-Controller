/** @file Calibration.hpp @brief Static axis rotations and sensor bias/scale calibration. */
#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include "shahbaz/math/Vector.hpp"
namespace shahbaz::sensor_calibration {
enum class Rotation : std::uint8_t { R0,R1,R2,R3,R4,R5,R6,R7,R8,R9,R10,R11,R12,R13,R14,R15,R16,R17,R18,R19,R20,R21,R22,R23, BoardForwardXComponentsUp=24 };
struct SignedPermutation final { std::array<std::uint8_t,3> axis; std::array<std::int8_t,3> sign; };
inline constexpr std::array<SignedPermutation,24> kRotations{{
{{0,1,2},{1,1,1}},{{0,1,2},{1,-1,-1}},{{0,1,2},{-1,1,-1}},{{0,1,2},{-1,-1,1}},
{{0,2,1},{1,1,-1}},{{0,2,1},{1,-1,1}},{{0,2,1},{-1,1,1}},{{0,2,1},{-1,-1,-1}},
{{1,0,2},{1,1,-1}},{{1,0,2},{1,-1,1}},{{1,0,2},{-1,1,1}},{{1,0,2},{-1,-1,-1}},
{{1,2,0},{1,1,1}},{{1,2,0},{1,-1,-1}},{{1,2,0},{-1,1,-1}},{{1,2,0},{-1,-1,1}},
{{2,0,1},{1,1,1}},{{2,0,1},{1,-1,-1}},{{2,0,1},{-1,1,-1}},{{2,0,1},{-1,-1,1}},
{{2,1,0},{1,1,-1}},{{2,1,0},{1,-1,1}},{{2,1,0},{-1,1,1}},{{2,1,0},{-1,-1,-1}} }};
[[nodiscard]] inline bool rotate(const shahbaz::math::Vector3f& v, Rotation r, shahbaz::math::Vector3f& out) noexcept
{ const auto idx=static_cast<std::uint8_t>(r);if(idx>24U)return false;const auto& m=kRotations[idx==24U?1U:idx];const float in[3]{v.x,v.y,v.z};out={in[m.axis[0]]*m.sign[0],in[m.axis[1]]*m.sign[1],in[m.axis[2]]*m.sign[2]};return true; }
class AccelerometerCalibration final {
public:
    explicit AccelerometerCalibration(Rotation rotation=Rotation::BoardForwardXComponentsUp) noexcept:rotation_(rotation){}
    [[nodiscard]] bool configure(shahbaz::math::Vector3f offset, shahbaz::math::Vector3f scale) noexcept
    {if(!offset.is_finite()||!scale.is_finite()||scale.x<=0||scale.y<=0||scale.z<=0)return false;offset_=offset;scale_=scale;return true;}
    [[nodiscard]] bool apply(shahbaz::math::Vector3f in, shahbaz::math::Vector3f& out) const noexcept
    {if(!in.is_finite())return false;return rotate({(in.x-offset_.x)*scale_.x,(in.y-offset_.y)*scale_.y,(in.z-offset_.z)*scale_.z},rotation_,out);}
private: Rotation rotation_;shahbaz::math::Vector3f offset_{};shahbaz::math::Vector3f scale_{1,1,1};
};
class GyroscopeCalibration final {
public:
    explicit GyroscopeCalibration(Rotation rotation=Rotation::BoardForwardXComponentsUp) noexcept:rotation_(rotation){}
    [[nodiscard]] bool configure(shahbaz::math::Vector3f offset) noexcept {if(!offset.is_finite())return false;offset_=offset;return true;}
    [[nodiscard]] bool apply(shahbaz::math::Vector3f in, shahbaz::math::Vector3f& out) const noexcept
    {if(!in.is_finite())return false;return rotate(in-offset_,rotation_,out);}
private: Rotation rotation_;shahbaz::math::Vector3f offset_{};
};
class BarometerCalibration final {
public:
    [[nodiscard]] bool set_reference_pressure(float pressure_pa) noexcept {if(!std::isfinite(pressure_pa)||pressure_pa<30000.0F||pressure_pa>120000.0F)return false;reference_pa_=pressure_pa;ready_=true;return true;}
    [[nodiscard]] bool relative_altitude(float pressure_pa,float& altitude_m) const noexcept {if(!ready_||!std::isfinite(pressure_pa)||pressure_pa<1000.0F||pressure_pa>120000.0F)return false;altitude_m=44330.0F*(1.0F-std::pow(pressure_pa/reference_pa_,0.19029496F));return std::isfinite(altitude_m);}
private:float reference_pa_{101325.0F};bool ready_{false};
};
} // namespace shahbaz::sensor_calibration
