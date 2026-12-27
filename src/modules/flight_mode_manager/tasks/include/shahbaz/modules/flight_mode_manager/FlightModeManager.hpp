/** @file FlightModeManager.hpp @brief Static-storage flight task selection and trajectory generation. */
#pragma once
#include <cmath>
#include <new>
#include "messages.hpp"
namespace shahbaz::modules::flight_mode_manager {
enum class Mode:std::uint8_t{ManualAltitude,Takeoff,Descend,FailsafeHold};
struct Input final{msg::ManualControlSetpoint manual{};msg::VehicleLocalPosition position{};float yaw{0};std::uint64_t now{0};};
struct ManualAltitudeTask{float locked_z{0};bool locked{false};bool init(const Input&i)noexcept{if(!i.position.z_valid)return false;locked_z=i.position.z_m;locked=true;return true;}msg::TrajectorySetpoint update(const Input&i)noexcept{msg::TrajectorySetpoint o{};if(!i.position.z_valid||!i.manual.valid)return o;const float stick=i.manual.throttle-0.5F;o.timestamp=i.now;o.timestamp_sample=i.position.timestamp_sample;o.yaw_rad=i.yaw;o.tilt_x_rad=i.manual.roll*0.35F;o.tilt_y_rad=i.manual.pitch*0.35F;if(std::fabs(stick)>0.05F){o.z_m=NAN;o.vz_m_s=-stick*0.8F;locked=false;}else{if(!locked){locked_z=i.position.z_m;locked=true;}o.z_m=locked_z;o.vz_m_s=0;}o.valid=true;return o;}};
struct TakeoffTask{float target_z{0};bool init(const Input&i,float height=1.0F)noexcept{if(!i.position.z_valid)return false;target_z=i.position.z_m-height;return true;}msg::TrajectorySetpoint update(const Input&i)const noexcept{msg::TrajectorySetpoint o{};o.timestamp=i.now;o.timestamp_sample=i.position.timestamp_sample;o.z_m=target_z;o.vz_m_s=-0.5F;o.yaw_rad=i.yaw;o.tilt_x_rad=o.tilt_y_rad=0;o.valid=i.position.z_valid;return o;}};
struct DescendTask{msg::TrajectorySetpoint update(const Input&i)const noexcept{msg::TrajectorySetpoint o{};o.timestamp=i.now;o.timestamp_sample=i.position.timestamp_sample;o.z_m=NAN;o.vz_m_s=0.25F;o.yaw_rad=i.yaw;o.tilt_x_rad=o.tilt_y_rad=0;o.valid=i.position.z_valid;return o;}};
struct FailsafeHoldTask{float z{0};bool init(const Input&i)noexcept{if(!i.position.z_valid)return false;z=i.position.z_m;return true;}msg::TrajectorySetpoint update(const Input&i)const noexcept{msg::TrajectorySetpoint o{};o.timestamp=i.now;o.timestamp_sample=i.position.timestamp_sample;o.z_m=z;o.vz_m_s=0;o.yaw_rad=i.yaw;o.tilt_x_rad=o.tilt_y_rad=0;o.valid=i.position.z_valid;return o;}};
union TaskUnion{ManualAltitudeTask manual;TakeoffTask takeoff;DescendTask descend;FailsafeHoldTask failsafe;TaskUnion(){}~TaskUnion(){}};
class FlightModeManager final{
public:bool select(Mode m,const Input&i)noexcept{mode_=m;switch(m){case Mode::ManualAltitude:new(&tasks_.manual)ManualAltitudeTask{};return tasks_.manual.init(i);case Mode::Takeoff:new(&tasks_.takeoff)TakeoffTask{};return tasks_.takeoff.init(i);case Mode::Descend:new(&tasks_.descend)DescendTask{};return i.position.z_valid;case Mode::FailsafeHold:new(&tasks_.failsafe)FailsafeHoldTask{};return tasks_.failsafe.init(i);}return false;}
 [[nodiscard]]msg::TrajectorySetpoint update(const Input&i)noexcept{switch(mode_){case Mode::ManualAltitude:return tasks_.manual.update(i);case Mode::Takeoff:return tasks_.takeoff.update(i);case Mode::Descend:return tasks_.descend.update(i);case Mode::FailsafeHold:return tasks_.failsafe.update(i);}return {};}
 [[nodiscard]]Mode mode()const noexcept{return mode_;}static constexpr std::size_t task_storage_size()noexcept{return sizeof(TaskUnion);}
private:TaskUnion tasks_{};Mode mode_{Mode::FailsafeHold};
};
} // namespace shahbaz::modules::flight_mode_manager
