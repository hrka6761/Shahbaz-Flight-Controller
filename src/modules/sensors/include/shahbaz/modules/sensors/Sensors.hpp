/** @file Sensors.hpp @brief Sensor freshness/finite validation and standardized sensor transforms. */
#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include "messages.hpp"
#include "shahbaz/math/Vector.hpp"
#include "shahbaz/sensor_calibration/Calibration.hpp"
namespace shahbaz::modules::sensors {
class DataValidator final{
public:
    [[nodiscard]] bool check(const float* values,std::size_t count,std::uint64_t sample,std::uint64_t now,std::uint64_t max_age,float min,float max,std::uint64_t stuck_us,float epsilon=1e-6F)noexcept
    {if(values==nullptr||count==0||count>last_.size()||now<sample||now-sample>max_age||min>max)return false;for(std::size_t i=0;i<count;++i)if(!std::isfinite(values[i])||values[i]<min||values[i]>max)return false;bool changed=!initialized_||count!=count_;for(std::size_t i=0;i<count&&!changed;++i)changed=std::fabs(values[i]-last_[i])>epsilon;if(changed){initialized_=true;count_=count;for(std::size_t i=0;i<count;++i)last_[i]=values[i];last_change_=now;return true;}return now>=last_change_&&now-last_change_<=stuck_us;}
private:std::array<float,6>last_{};std::size_t count_{0};std::uint64_t last_change_{0};bool initialized_{false};
};
class VehicleIMU final{
public:
    VehicleIMU() noexcept = default;
    VehicleIMU(sensor_calibration::AccelerometerCalibration accel,sensor_calibration::GyroscopeCalibration gyro)noexcept:accel_(accel),gyro_(gyro){}
    [[nodiscard]] bool process(const msg::SensorAccel& a,const msg::SensorGyro& g,std::uint64_t now,msg::SensorCombined& out)noexcept
    {out=msg::SensorCombined{};if(!a.valid||!g.valid||a.timestamp_sample!=g.timestamp_sample||now<a.timestamp_sample)return false;math::Vector3f av{},gv{};if(!accel_.apply({a.xyz_m_s2[0],a.xyz_m_s2[1],a.xyz_m_s2[2]},av)||!gyro_.apply({g.xyz_rad_s[0],g.xyz_rad_s[1],g.xyz_rad_s[2]},gv))return false;float dt=previous_==0?0.0F:static_cast<float>(a.timestamp_sample-previous_)*1e-6F;if(previous_!=0&&a.timestamp_sample<=previous_)return false;out.timestamp=now;out.timestamp_sample=a.timestamp_sample;out.gyro_rad[0]=gv.x;out.gyro_rad[1]=gv.y;out.gyro_rad[2]=gv.z;out.accel_m_s2[0]=av.x;out.accel_m_s2[1]=av.y;out.accel_m_s2[2]=av.z;out.gyro_integral_dt_s=dt;out.accel_integral_dt_s=dt;out.valid_flags=3U;out.valid=true;previous_=a.timestamp_sample;return true;}
private:sensor_calibration::AccelerometerCalibration accel_;sensor_calibration::GyroscopeCalibration gyro_;std::uint64_t previous_{0};
};
class VehicleAirData final{
public:
    [[nodiscard]] bool set_ground_reference(float pressure_pa)noexcept{return baro_.set_reference_pressure(pressure_pa);}
    [[nodiscard]] bool process(const msg::SensorBaro& in,std::uint64_t now,msg::VehicleAirData& out)const noexcept{out=msg::VehicleAirData{};if(!in.valid||now<in.timestamp_sample)return false;float alt=0;if(!baro_.relative_altitude(in.pressure_pa,alt))return false;out.timestamp=now;out.timestamp_sample=in.timestamp_sample;out.pressure_pa=in.pressure_pa;out.temperature_c=in.temperature_c;out.baro_alt_rel_m=alt;out.valid=true;return true;}
private:sensor_calibration::BarometerCalibration baro_;
};
} // namespace shahbaz::modules::sensors
