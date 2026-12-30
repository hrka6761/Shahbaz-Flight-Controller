/**
 * @file mc_pos_control_test.cpp
 * @brief Vertical PID, constrained thrust math, takeoff and WorkQueue integration.
 */
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <gtest/gtest.h>
#include "fake_platform.hpp"
#include "shahbaz/math/Quaternion.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/mc_pos_control/ControlMath.hpp"
#include "shahbaz/modules/mc_pos_control/PositionControl.hpp"
#include "shahbaz/modules/mc_pos_control/PositionControlModule.hpp"
#include "shahbaz/modules/mc_pos_control/TakeoffHandling.hpp"

namespace {
constexpr float kPi = 3.14159265358979323846F;
constexpr float radians(const float degrees) noexcept
{
    return degrees * kPi / 180.0F;
}
using shahbaz::math::Quatf;
using shahbaz::math::Vector3f;
using shahbaz::msg::ActuatorArmed;
using shahbaz::msg::ControlAllocatorStatus;
using shahbaz::msg::TrajectorySetpoint;
using shahbaz::msg::VehicleAttitudeSetpoint;
using shahbaz::msg::VehicleControlMode;
using shahbaz::msg::VehicleLandDetected;
using shahbaz::msg::VehicleLocalPosition;
using shahbaz::msg::VehicleThrustSetpoint;
using shahbaz::msg::FailsafeFlags;
using shahbaz::modules::mc_pos_control::Config;
using shahbaz::modules::mc_pos_control::ControlMath;
using shahbaz::modules::mc_pos_control::PositionControl;
using shahbaz::modules::mc_pos_control::PositionControlModule;
using shahbaz::modules::mc_pos_control::PositionControlModuleConfig;
using shahbaz::modules::mc_pos_control::TakeoffHandling;
using shahbaz::modules::mc_pos_control::TakeoffState;
using shahbaz::test::FakeClock;
using shahbaz::test::HostMutex;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;
using shahbaz::platform::hrt_abstime;
VehicleLocalPosition position(const std::uint64_t t,const float z=0,const float vz=0,
                              const bool zv=true,const bool vzv=true) {
    VehicleLocalPosition p{}; p.timestamp=t; p.timestamp_sample=t;
    p.z_m=zv?z:shahbaz::msg::kInvalidFloat;
    p.vz_m_s=vzv?vz:shahbaz::msg::kInvalidFloat;
    p.z_valid=zv; p.vz_valid=vzv; p.valid=zv||vzv;
    p.z_uncertainty_m=.05F; p.vz_uncertainty_m_s=.05F; return p;
}
VehicleLandDetected land(const std::uint64_t t,const bool c=true) {
    VehicleLandDetected p{}; p.timestamp=t; p.timestamp_sample=t;
    p.ground_contact=c; p.landed=c; p.valid=true; return p;
}
TrajectorySetpoint trajectory(const std::uint64_t t,const float z=0,
        const float vz=shahbaz::msg::kInvalidFloat) {
    TrajectorySetpoint p{}; p.timestamp=t; p.timestamp_sample=t;
    p.z_m=z; p.vz_m_s=vz; p.tilt_x_rad=0; p.tilt_y_rad=0;
    p.yaw_rad=0; p.yawspeed_rad_s=0; p.valid=true; return p;
}
ActuatorArmed armed(const std::uint64_t t,const bool on=true) {
    ActuatorArmed p{}; p.timestamp=t; p.timestamp_sample=t;
    p.armed=on; p.valid=true; return p;
}
FailsafeFlags failsafe_flags(const std::uint64_t t) {
    FailsafeFlags p{};
    p.timestamp = t;
    p.timestamp_sample = t;
    p.valid = true;
    return p;
}
VehicleControlMode mode(const std::uint64_t t,const bool altitude=true,
        const bool auto_takeoff=false,const bool manual=true) {
    VehicleControlMode p{}; p.timestamp=t; p.timestamp_sample=t;
    p.manual_enabled=manual; p.altitude_enabled=altitude;
    p.auto_takeoff_enabled=auto_takeoff; p.valid=true; return p;
}
ControlAllocatorStatus allocation(const std::uint64_t t) {
    ControlAllocatorStatus p{}; p.timestamp=t; p.timestamp_sample=t;
    p.saturation_flags=0U; p.limiting_scale=1.0F;
    p.achieved_thrust=.5F; p.valid=true; return p;
}
hrt_abstime fake_now(void* c) noexcept { return static_cast<FakeClock*>(c)->now(); }
void noop_topic_callback(void*) noexcept {}
float magnitude(const VehicleThrustSetpoint& p) noexcept {
    return std::sqrt(p.xyz[0]*p.xyz[0]+p.xyz[1]*p.xyz[1]+p.xyz[2]*p.xyz[2]);
}
} // namespace

TEST(PositionControlFailsafePolicy, BarometerFailureUsesCommanderDescentSetpoint)
{
    FailsafeFlags flags{};
    flags.timestamp = flags.timestamp_sample = 100U;
    flags.valid = true;
    flags.reason = shahbaz::msg::FailsafeReason::BarometerFailure;
    flags.emergency_descent = true;
    flags.vertical_speed_setpoint_m_s = 0.3F;

    VehicleLocalPosition position{};
    position.valid = position.z_valid = position.vz_valid = true;
    position.timestamp = position.timestamp_sample = 100U;
    position.z_m = 1.0F;
    position.vz_m_s = 0.0F;
    // ToF is intentionally unavailable during the first descent phase.
    position.hagl_valid = false;

    float z_setpoint = 0.0F;
    float vertical_speed_setpoint = 0.0F;
    ASSERT_TRUE(PositionControlModule::apply_failsafe_override(
        flags, position, z_setpoint, vertical_speed_setpoint));
    EXPECT_TRUE(std::isnan(z_setpoint));
    EXPECT_FLOAT_EQ(vertical_speed_setpoint, 0.3F);
}

TEST(PositionControlFailsafePolicy, ToFFinalLandingRequiresValidRangeAndHagl)
{
    FailsafeFlags flags{};
    flags.valid = true;
    flags.reason = shahbaz::msg::FailsafeReason::BarometerFailure;
    flags.tof_final_land = true;
    flags.tof_distance_m = 1.1F;

    VehicleLocalPosition position{};
    position.hagl_valid = true;
    position.hagl_m = 1.1F;

    float z_setpoint = shahbaz::msg::kInvalidFloat;
    float vertical_speed_setpoint = 0.25F;
    EXPECT_TRUE(PositionControlModule::apply_failsafe_override(
        flags, position, z_setpoint, vertical_speed_setpoint));
    EXPECT_TRUE(std::isnan(z_setpoint));
    EXPECT_FLOAT_EQ(vertical_speed_setpoint, 0.25F);

    position.hagl_valid = false;
    EXPECT_FALSE(PositionControlModule::apply_failsafe_override(
        flags, position, z_setpoint, vertical_speed_setpoint));
    position.hagl_valid = true;
    flags.tof_distance_m = 2.5F;
    EXPECT_FALSE(PositionControlModule::apply_failsafe_override(
        flags, position, z_setpoint, vertical_speed_setpoint));
}

TEST(PositionControlFailsafePolicy, UndefinedDualAltitudeFailureAndControlFaultFailClosed)
{
    FailsafeFlags flags{};
    flags.valid = true;
    VehicleLocalPosition position{};
    float z_setpoint = 0.0F;
    float vertical_speed_setpoint = 0.0F;

    flags.reason = shahbaz::msg::FailsafeReason::BarometerAndTofFailure;
    EXPECT_FALSE(PositionControlModule::apply_failsafe_override(
        flags, position, z_setpoint, vertical_speed_setpoint));

    flags.reason = shahbaz::msg::FailsafeReason::BarometerFailure;
    flags.control_failure = true;
    flags.emergency_descent = true;
    flags.vertical_speed_setpoint_m_s = 0.3F;
    EXPECT_FALSE(PositionControlModule::apply_failsafe_override(
        flags, position, z_setpoint, vertical_speed_setpoint));
}

TEST(ControlMath, LimitTiltPreservesMagnitudeAndClampsDirection) {
    Vector3f v{2,0,-1}; const float n=v.norm();
    ASSERT_TRUE(ControlMath::limitTilt(v,.5F));
    EXPECT_NEAR(v.norm(),n,1e-5F);
    EXPECT_NEAR(std::atan2(std::fabs(v.x),-v.z),.5F,1e-5F);
}
TEST(ControlMath, RejectsInvalidVectorsAndTilt) {
    Vector3f z{}; Vector3f down{0,0,1};
    Vector3f nan{std::numeric_limits<float>::quiet_NaN(),0,-1};
    EXPECT_FALSE(ControlMath::limitTilt(z,.5F));
    EXPECT_FALSE(ControlMath::limitTilt(down,.5F));
    EXPECT_FALSE(ControlMath::limitTilt(nan,.5F));
}
TEST(ControlMath, QuaternionAlignsBodyNegativeZWithLocalNedThrust) {
    const Vector3f request{.2F,-.1F,-.8F}; const float n=request.norm();
    VehicleThrustSetpoint thrust{}; VehicleAttitudeSetpoint att{};
    ASSERT_TRUE(ControlMath::thrustToAttitude(request,radians(30),.6F,500,400,.1F,thrust,att));
    ASSERT_TRUE(thrust.valid); ASSERT_TRUE(att.valid);
    const Quatf q{att.q_d[0],att.q_d[1],att.q_d[2],att.q_d[3]};
    EXPECT_NEAR(q.norm_squared(),1,1e-5F);
    Vector3f expected=request; ASSERT_TRUE(ControlMath::limitTilt(expected,.6F));
    expected=expected/expected.norm();
    const Vector3f actual=q.rotate({0,0,-1});
    EXPECT_NEAR(actual.x,expected.x,1e-5F);
    EXPECT_NEAR(actual.y,expected.y,1e-5F);
    EXPECT_NEAR(actual.z,expected.z,1e-5F);
    EXPECT_NEAR(thrust.xyz[2],-n,1e-5F);
    EXPECT_EQ(att.timestamp_sample,400U);
}
TEST(ControlMath, RejectsInvalidYawWithoutValidOutputs) {
    VehicleThrustSetpoint thrust{}; VehicleAttitudeSetpoint att{};
    EXPECT_FALSE(ControlMath::thrustToAttitude({0,0,-.5F},
        std::numeric_limits<float>::infinity(),.5F,100,100,0,thrust,att));
    EXPECT_FALSE(thrust.valid); EXPECT_FALSE(att.valid);
}
TEST(McPosControl, ZeroErrorProducesHoverThrustAndLevelAttitude) {
    PositionControl c{}; VehicleThrustSetpoint thrust{}; VehicleAttitudeSetpoint att{};
    ASSERT_TRUE(c.update(position(100000),0,shahbaz::msg::kInvalidFloat,
        0,0,0,.01F,100000,thrust,att));
    EXPECT_NEAR(thrust.xyz[2],-.5F,1e-5F);
    EXPECT_TRUE(att.valid); EXPECT_NEAR(att.q_d[0],1,1e-5F);
}
TEST(McPosControl, NEDSignClimbDescentAndVelocityFallback) {
    PositionControl climb{},descend{},fallback{};
    VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};
    ASSERT_TRUE(climb.update(position(100000),-2,shahbaz::msg::kInvalidFloat,
        0,0,0,.01F,100000,thrust,att));
    EXPECT_NEAR(climb.last_vz_setpoint(),-1,1e-6F); EXPECT_LT(thrust.xyz[2],-.5F);
    ASSERT_TRUE(descend.update(position(100000),2,shahbaz::msg::kInvalidFloat,
        0,0,0,.01F,100000,thrust,att));
    EXPECT_NEAR(descend.last_vz_setpoint(),.5F,1e-6F); EXPECT_GT(thrust.xyz[2],-.5F);
    auto p=position(100000,shahbaz::msg::kInvalidFloat,0,false,true);
    p.hagl_valid=true;p.hagl_m=.2F;
    ASSERT_TRUE(fallback.update(p,shahbaz::msg::kInvalidFloat,-.3F,
        0,0,0,.01F,100000,thrust,att));
    EXPECT_NEAR(fallback.last_vz_setpoint(),-.3F,1e-6F);
}
TEST(McPosControl, InvalidEkfVelocityFailsClosedAndResetsIntegral) {
    Config cfg{};cfg.ki_vz=1;PositionControl c{cfg};
    VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};
    ASSERT_TRUE(c.update(position(100000),-1,shahbaz::msg::kInvalidFloat,
        0,0,0,.01F,100000,thrust,att));
    EXPECT_NE(c.integral(),0);
    EXPECT_FALSE(c.update(position(110000,0,0,false,false),
        shahbaz::msg::kInvalidFloat,shahbaz::msg::kInvalidFloat,
        0,0,0,.01F,110000,thrust,att));
    EXPECT_FALSE(thrust.valid);EXPECT_FALSE(att.valid);EXPECT_FLOAT_EQ(c.integral(),0);
}
TEST(McPosControl, ThrustBoundsHorizontalMarginAndTiltCone) {
    Config cfg{};cfg.kp_vz=1;cfg.thrust_max=.9F;cfg.horizontal_thrust_margin=.2F;
    cfg.max_tilt_rad=.5F;PositionControl c{cfg};
    VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};
    ASSERT_TRUE(c.update(position(100000),-2,shahbaz::msg::kInvalidFloat,
        1,1,radians(20),.01F,100000,thrust,att));
    EXPECT_LE(magnitude(thrust),.7F+1e-5F);
    const Quatf q{att.q_d[0],att.q_d[1],att.q_d[2],att.q_d[3]};
    const Vector3f down=q.rotate({0,0,1});
    const float tilt=std::atan2(std::hypot(down.x,down.y),down.z);
    EXPECT_LE(tilt,cfg.max_tilt_rad+1e-5F);
}
TEST(McPosControl, DownwardAccelerationFeedbackIncreasesUpwardThrust) {
    Config cfg{};
    cfg.kp_vz = 0.01F;
    cfg.ki_vz = 0.0F;
    cfg.kd_vz = 0.1F;
    cfg.derivative_filter_tau_s = 0.0F;
    PositionControl c{cfg};
    VehicleThrustSetpoint thrust{};
    VehicleAttitudeSetpoint attitude{};
    ASSERT_TRUE(c.update(position(100000U), 0.0F, shahbaz::msg::kInvalidFloat,
        0.0F, 0.0F, 0.0F, 0.01F, 100000U, thrust, attitude));
    ASSERT_TRUE(c.update(position(110000U, 0.0F, 0.2F), 0.0F,
        shahbaz::msg::kInvalidFloat, 0.0F, 0.0F, 0.0F,
        0.01F, 110000U, thrust, attitude));
    EXPECT_LT(thrust.xyz[2U], -0.5F);
}

TEST(McPosControl, NanYawRateMeansNoYawFeedForward) {
    PositionControl c{};
    VehicleThrustSetpoint thrust{};
    VehicleAttitudeSetpoint attitude{};
    ASSERT_TRUE(c.update(position(120000U), 0.0F, shahbaz::msg::kInvalidFloat,
        0.0F, 0.0F, 0.0F, 0.01F, 120000U, thrust, attitude,
        1.0F, false, shahbaz::msg::kInvalidFloat));
    EXPECT_TRUE(thrust.valid);
    EXPECT_TRUE(attitude.valid);
    EXPECT_TRUE(std::isnan(attitude.yaw_sp_move_rate_rad_s));
}

TEST(McPosControl, ZeroTakeoffRampKeepsAttitudeValidAndThrustZero) {
    PositionControl c{};VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};
    ASSERT_TRUE(c.update(position(100000),0,shahbaz::msg::kInvalidFloat,
        .2F,0,.3F,.01F,100000,thrust,att,0));
    EXPECT_TRUE(att.valid);EXPECT_TRUE(thrust.valid);EXPECT_NEAR(magnitude(thrust),0,1e-6F);
}
TEST(McPosControl, AntiWindupStopsIntegrationIntoLimitsAndAllocatorSaturation) {
    Config cfg{};cfg.kp_vz=1;cfg.ki_vz=1;
    PositionControl upper{cfg},lower{cfg},sat{cfg};
    VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};
    ASSERT_TRUE(upper.update(position(100000),-2,shahbaz::msg::kInvalidFloat,
        0,0,0,.01F,100000,thrust,att));EXPECT_FLOAT_EQ(upper.integral(),0);
    ASSERT_TRUE(lower.update(position(100000,0,-2),2,shahbaz::msg::kInvalidFloat,
        0,0,0,.01F,100000,thrust,att));EXPECT_FLOAT_EQ(lower.integral(),0);
    ASSERT_TRUE(sat.update(position(100000),-1,shahbaz::msg::kInvalidFloat,
        0,0,0,.01F,100000,thrust,att,1,true));EXPECT_FLOAT_EQ(sat.integral(),0);
}
TEST(McPosControl, InvalidTimingTiltAndStaleOrFuturePositionRejected) {
    PositionControl c{};VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};
    EXPECT_FALSE(c.update(position(100000),0,shahbaz::msg::kInvalidFloat,0,0,0,0,100000,thrust,att));
    EXPECT_FALSE(c.update(position(100000),0,shahbaz::msg::kInvalidFloat,std::numeric_limits<float>::quiet_NaN(),0,0,.01F,100000,thrust,att));
    EXPECT_FALSE(c.update(position(100001),0,shahbaz::msg::kInvalidFloat,0,0,0,.01F,100000,thrust,att));
    EXPECT_FALSE(c.update(position(100000),0,shahbaz::msg::kInvalidFloat,0,0,0,.01F,300001,thrust,att));
}
TEST(McPosControl, InvalidConfigurationFailsClosed) {
    Config cfg{};cfg.horizontal_thrust_margin=.9F;PositionControl c{cfg};
    EXPECT_FALSE(c.valid_config());
    VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};
    EXPECT_FALSE(c.update(position(100),0,shahbaz::msg::kInvalidFloat,0,0,0,.01F,100,thrust,att));
}
TEST(TakeoffHandling, SpoolupRequiresRequestGroundContactAndRampsOnExactTime) {
    TakeoffHandling t{100,200};
    EXPECT_EQ(t.update(true,false,true,0),TakeoffState::Spoolup);
    EXPECT_EQ(t.update(true,false,true,99),TakeoffState::Spoolup);
    EXPECT_EQ(t.update(true,false,true,100),TakeoffState::ReadyForTakeoff);
    EXPECT_EQ(t.update(true,true,false,110),TakeoffState::ReadyForTakeoff);
    EXPECT_EQ(t.update(true,true,true,120),TakeoffState::Rampup);
    EXPECT_NEAR(t.ramp_fraction(220),.5F,1e-6F);
    EXPECT_EQ(t.update(true,false,false,320),TakeoffState::Flight);
    EXPECT_FLOAT_EQ(t.ramp_fraction(320),1);
}
TEST(TakeoffHandling, DisarmClockRewindAndInvalidDurationFailSafe) {
    TakeoffHandling t{100,200};
    EXPECT_EQ(t.update(true,false,true,0),TakeoffState::Spoolup);
    EXPECT_EQ(t.update(true,false,true,100),TakeoffState::ReadyForTakeoff);
    EXPECT_EQ(t.update(true,true,true,110),TakeoffState::Rampup);
    EXPECT_EQ(t.update(false,true,true,120),TakeoffState::Disarmed);
    EXPECT_EQ(t.update(true,false,true,130),TakeoffState::Spoolup);
    EXPECT_EQ(t.update(true,false,true,230),TakeoffState::ReadyForTakeoff);
    EXPECT_EQ(t.update(true,true,true,240),TakeoffState::Rampup);
    EXPECT_EQ(t.update(true,false,false,235),TakeoffState::Spoolup);
    TakeoffHandling bad{0,100};EXPECT_FALSE(bad.valid_config());
    EXPECT_EQ(bad.update(true,true,true,100),TakeoffState::Disarmed);
}
TEST(McPosControlIntegration, TakeoffRampControlsVerticalThrustSmoothly) {
    TakeoffHandling t{100,200};PositionControl c{};
    VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};
    EXPECT_EQ(t.update(true,false,true,0),TakeoffState::Spoolup);
    ASSERT_TRUE(c.update(position(0),0,shahbaz::msg::kInvalidFloat,0,0,0,.01F,0,thrust,att,t.ramp_fraction(0)));
    EXPECT_TRUE(att.valid);EXPECT_NEAR(magnitude(thrust),0,1e-6F);
    EXPECT_EQ(t.update(true,false,true,100),TakeoffState::ReadyForTakeoff);
    ASSERT_TRUE(c.update(position(100),0,shahbaz::msg::kInvalidFloat,0,0,0,.01F,100,thrust,att,t.ramp_fraction(100)));
    EXPECT_NEAR(magnitude(thrust),0,1e-6F);
    EXPECT_EQ(t.update(true,true,true,110),TakeoffState::Rampup);
    ASSERT_TRUE(c.update(position(110),0,shahbaz::msg::kInvalidFloat,0,0,0,.01F,110,thrust,att,t.ramp_fraction(110)));
    ASSERT_TRUE(c.update(position(210),0,shahbaz::msg::kInvalidFloat,0,0,0,.01F,210,thrust,att,t.ramp_fraction(210)));
    EXPECT_NEAR(magnitude(thrust),.25F,1e-5F);
    EXPECT_EQ(t.update(true,false,false,310),TakeoffState::Flight);
    ASSERT_TRUE(c.update(position(310),0,shahbaz::msg::kInvalidFloat,0,0,0,.01F,310,thrust,att,t.ramp_fraction(310)));
    EXPECT_NEAR(magnitude(thrust),.5F,1e-5F);
}
TEST(PositionControlModule, RunsTakeoffRampAndPublishesBothSetpoints) {
    HostMutex data,callbacks,queue_mutex;FakeClock clock;clock.advance_us(1000000);
    WorkQueue queue{queue_mutex};
    Topic<VehicleLocalPosition> pos{shahbaz::msg::TopicId::VehicleLocalPosition,data,callbacks};
    Topic<TrajectorySetpoint> traj{shahbaz::msg::TopicId::TrajectorySetpoint,data,callbacks};
    Topic<ActuatorArmed> arm{shahbaz::msg::TopicId::ActuatorArmed,data,callbacks};
    Topic<VehicleLandDetected> ld{shahbaz::msg::TopicId::VehicleLandDetected,data,callbacks};
    Topic<VehicleControlMode> md{shahbaz::msg::TopicId::VehicleControlMode,data,callbacks};
    Topic<ControlAllocatorStatus> al{shahbaz::msg::TopicId::ControlAllocatorStatus,data,callbacks};
    Topic<FailsafeFlags> ff{shahbaz::msg::TopicId::FailsafeFlags,data,callbacks};
    Topic<VehicleAttitudeSetpoint> ao{shahbaz::msg::TopicId::VehicleAttitudeSetpoint,data,callbacks};
    Topic<VehicleThrustSetpoint> to{shahbaz::msg::TopicId::VehicleThrustSetpoint,data,callbacks};
    PositionControlModuleConfig cfg{};cfg.takeoff.spoolup_us=100000;
    cfg.takeoff.rampup_us=200000;cfg.update_interval_us=10000;
    cfg.maximum_control_dt_us=150000;cfg.controller.maximum_dt_s=.15F;
    PositionControlModule m{queue,&fake_now,&clock,pos,traj,arm,ld,md,al,ff,ao,to,cfg};
    ASSERT_TRUE(m.ready());ASSERT_EQ(m.start(),WorkQueueStatus::Ok);ASSERT_TRUE(queue.run_one(clock.now()));
    auto pub=[&](float zsp) {
        (void)traj.publish(trajectory(clock.now(),zsp));(void)arm.publish(armed(clock.now()));
        (void)ld.publish(land(clock.now()));(void)md.publish(mode(clock.now()));
        (void)al.publish(allocation(clock.now()));
        (void)ff.publish(failsafe_flags(clock.now()));(void)pos.publish(position(clock.now()));
        ASSERT_TRUE(queue.run_one(clock.now()));
    };
    pub(0);ASSERT_TRUE(m.last_update_valid());
    VehicleThrustSetpoint thrust{};VehicleAttitudeSetpoint att{};std::uint64_t gen=0;
    ASSERT_EQ(to.copy(thrust,gen),shahbaz::middleware::uorb::TopicStatus::Ok);
    ASSERT_EQ(ao.copy(att,gen),shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(thrust.valid);EXPECT_TRUE(att.valid);EXPECT_NEAR(magnitude(thrust),0,1e-6F);
    clock.advance_us(100000);pub(0);
    clock.advance_us(100000);pub(-.5F);
    clock.advance_us(100000);pub(-.5F);
    ASSERT_EQ(to.copy(thrust,gen),shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_NEAR(magnitude(thrust),.3125F,1e-4F);
    clock.advance_us(100000);pub(-.5F);
    ASSERT_EQ(to.copy(thrust,gen),shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_GT(magnitude(thrust),.5F);
}
TEST(PositionControlModule, DisarmedAndStaleEkfPublishInvalidSetpoints) {
    HostMutex data,callbacks,queue_mutex;FakeClock clock;clock.advance_us(300000);
    WorkQueue queue{queue_mutex};
    Topic<VehicleLocalPosition> pos{shahbaz::msg::TopicId::VehicleLocalPosition,data,callbacks};
    Topic<TrajectorySetpoint> traj{shahbaz::msg::TopicId::TrajectorySetpoint,data,callbacks};
    Topic<ActuatorArmed> arm{shahbaz::msg::TopicId::ActuatorArmed,data,callbacks};
    Topic<VehicleLandDetected> ld{shahbaz::msg::TopicId::VehicleLandDetected,data,callbacks};
    Topic<VehicleControlMode> md{shahbaz::msg::TopicId::VehicleControlMode,data,callbacks};
    Topic<ControlAllocatorStatus> al{shahbaz::msg::TopicId::ControlAllocatorStatus,data,callbacks};
    Topic<FailsafeFlags> ff{shahbaz::msg::TopicId::FailsafeFlags,data,callbacks};
    Topic<VehicleAttitudeSetpoint> ao{shahbaz::msg::TopicId::VehicleAttitudeSetpoint,data,callbacks};
    Topic<VehicleThrustSetpoint> to{shahbaz::msg::TopicId::VehicleThrustSetpoint,data,callbacks};
    PositionControlModuleConfig cfg{};cfg.controller.maximum_position_age_us=100;
    cfg.maximum_trajectory_age_us=100;cfg.maximum_land_age_us=100;
    cfg.maximum_arm_mode_age_us=100;cfg.update_interval_us=50;
    PositionControlModule m{queue,&fake_now,&clock,pos,traj,arm,ld,md,al,ff,ao,to,cfg};
    ASSERT_TRUE(m.ready());ASSERT_EQ(m.start(),WorkQueueStatus::Ok);ASSERT_TRUE(queue.run_one(clock.now()));
    (void)traj.publish(trajectory(clock.now()));(void)arm.publish(armed(clock.now(),false));
    (void)ld.publish(land(clock.now()));(void)md.publish(mode(clock.now()));
    (void)al.publish(allocation(clock.now()));
        (void)ff.publish(failsafe_flags(clock.now()));(void)pos.publish(position(clock.now()));
    ASSERT_TRUE(queue.run_one(clock.now()));EXPECT_FALSE(m.last_update_valid());
    VehicleThrustSetpoint thrust{};std::uint64_t gen=0;
    ASSERT_EQ(to.copy(thrust,gen),shahbaz::middleware::uorb::TopicStatus::Ok);EXPECT_FALSE(thrust.valid);
    clock.advance_us(10);(void)traj.publish(trajectory(clock.now()));(void)arm.publish(armed(clock.now()));
    (void)ld.publish(land(clock.now()));(void)md.publish(mode(clock.now()));
    (void)al.publish(allocation(clock.now()));
        (void)ff.publish(failsafe_flags(clock.now()));(void)pos.publish(position(clock.now()));
    ASSERT_TRUE(queue.run_one(clock.now()));EXPECT_TRUE(m.last_update_valid());
    clock.advance_us(150);ASSERT_TRUE(queue.run_one(clock.now()));EXPECT_FALSE(m.last_update_valid());
    ASSERT_EQ(to.copy(thrust,gen),shahbaz::middleware::uorb::TopicStatus::Ok);EXPECT_FALSE(thrust.valid);
}
TEST(PositionControlModule, ExplicitUpwardTrajectoryStartsTakeoffRampWithoutManualMode) {
    HostMutex data, callbacks, queue_mutex;
    FakeClock clock;
    clock.advance_us(1000000U);
    WorkQueue queue{queue_mutex};
    Topic<VehicleLocalPosition> pos{shahbaz::msg::TopicId::VehicleLocalPosition, data, callbacks};
    Topic<TrajectorySetpoint> traj{shahbaz::msg::TopicId::TrajectorySetpoint, data, callbacks};
    Topic<ActuatorArmed> arm{shahbaz::msg::TopicId::ActuatorArmed, data, callbacks};
    Topic<VehicleLandDetected> ld{shahbaz::msg::TopicId::VehicleLandDetected, data, callbacks};
    Topic<VehicleControlMode> md{shahbaz::msg::TopicId::VehicleControlMode, data, callbacks};
    Topic<ControlAllocatorStatus> al{shahbaz::msg::TopicId::ControlAllocatorStatus, data, callbacks};
    Topic<FailsafeFlags> ff{shahbaz::msg::TopicId::FailsafeFlags, data, callbacks};
    Topic<VehicleAttitudeSetpoint> ao{shahbaz::msg::TopicId::VehicleAttitudeSetpoint, data, callbacks};
    Topic<VehicleThrustSetpoint> to{shahbaz::msg::TopicId::VehicleThrustSetpoint, data, callbacks};

    PositionControlModuleConfig cfg{};
    cfg.controller.ki_vz = 0.0F; // Isolate the takeoff ramp from integral buildup.
    cfg.takeoff.spoolup_us = 100000U;
    cfg.takeoff.rampup_us = 200000U;
    cfg.maximum_control_dt_us = 150000U;
    cfg.maximum_trajectory_age_us = 200000U;
    cfg.maximum_land_age_us = 200000U;
    cfg.maximum_arm_mode_age_us = 200000U;
    cfg.maximum_allocator_age_us = 200000U;
    cfg.controller.maximum_position_age_us = 200000U;

    PositionControlModule m{queue, &fake_now, &clock,
        pos, traj, arm, ld, md, al, ff, ao, to, cfg};
    ASSERT_TRUE(m.ready());
    ASSERT_EQ(m.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    auto publish_takeoff_epoch = [&](const std::uint64_t time_us) {
        if (time_us > clock.now()) {
            clock.advance_us(time_us - clock.now());
        }
        // Explicit takeoff is represented by a rising NED z target. The
        // regular manual and auto-takeoff control-mode flags are both false.
        (void)traj.publish(trajectory(time_us, -0.5F));
        (void)arm.publish(armed(time_us, true));
        (void)ld.publish(land(time_us, true));
        (void)md.publish(mode(time_us, true, false, false));
        (void)al.publish(allocation(time_us));
        (void)ff.publish(failsafe_flags(time_us));
        (void)pos.publish(position(time_us, 0.0F, 0.0F));
        ASSERT_TRUE(queue.run_one(clock.now()));
    };

    const std::uint64_t start = clock.now();
    publish_takeoff_epoch(start);
    VehicleThrustSetpoint thrust{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(to.copy(thrust, generation), shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_NEAR(magnitude(thrust), 0.0F, 1.0e-6F);

    publish_takeoff_epoch(start + 100000U); // Spoolup -> ReadyForTakeoff.
    ASSERT_EQ(to.copy(thrust, generation), shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_NEAR(magnitude(thrust), 0.0F, 1.0e-6F);

    publish_takeoff_epoch(start + 200000U); // Ready -> Rampup.
    publish_takeoff_epoch(start + 300000U); // Smoothstep ramp reaches 50%.
    ASSERT_TRUE(m.last_update_valid());
    ASSERT_EQ(to.copy(thrust, generation), shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_NEAR(magnitude(thrust), 0.3125F, 1.0e-4F);

    publish_takeoff_epoch(start + 400000U); // Rampup -> Flight.
    ASSERT_EQ(to.copy(thrust, generation), shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_NEAR(magnitude(thrust), 0.625F, 1.0e-4F);
}

TEST(PositionControlModule, AlreadyAirborneStartupDoesNotHoldCollectiveAtZero) {
    HostMutex data, callbacks, queue_mutex;
    FakeClock clock;
    clock.advance_us(2000000U);
    WorkQueue queue{queue_mutex};
    Topic<VehicleLocalPosition> pos{shahbaz::msg::TopicId::VehicleLocalPosition, data, callbacks};
    Topic<TrajectorySetpoint> traj{shahbaz::msg::TopicId::TrajectorySetpoint, data, callbacks};
    Topic<ActuatorArmed> arm{shahbaz::msg::TopicId::ActuatorArmed, data, callbacks};
    Topic<VehicleLandDetected> ld{shahbaz::msg::TopicId::VehicleLandDetected, data, callbacks};
    Topic<VehicleControlMode> md{shahbaz::msg::TopicId::VehicleControlMode, data, callbacks};
    Topic<ControlAllocatorStatus> al{shahbaz::msg::TopicId::ControlAllocatorStatus, data, callbacks};
    Topic<FailsafeFlags> ff{shahbaz::msg::TopicId::FailsafeFlags, data, callbacks};
    Topic<VehicleAttitudeSetpoint> ao{shahbaz::msg::TopicId::VehicleAttitudeSetpoint, data, callbacks};
    Topic<VehicleThrustSetpoint> to{shahbaz::msg::TopicId::VehicleThrustSetpoint, data, callbacks};

    PositionControlModuleConfig cfg{};
    cfg.takeoff.spoolup_us = 100U;
    cfg.takeoff.rampup_us = 200U;
    cfg.maximum_control_dt_us = 100000U;
    cfg.maximum_trajectory_age_us = 100000U;
    cfg.maximum_land_age_us = 100000U;
    cfg.maximum_arm_mode_age_us = 100000U;
    cfg.maximum_allocator_age_us = 100000U;
    cfg.controller.maximum_position_age_us = 100000U;
    PositionControlModule m{queue, &fake_now, &clock, pos, traj, arm, ld, md, al, ff, ao, to, cfg};
    ASSERT_TRUE(m.ready());
    ASSERT_EQ(m.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    auto publish_airborne_epoch = [&]() {
        (void)traj.publish(trajectory(clock.now(), 0.0F));
        (void)arm.publish(armed(clock.now(), true));
        (void)ld.publish(land(clock.now(), false));
        (void)md.publish(mode(clock.now()));
        (void)al.publish(allocation(clock.now()));
        (void)ff.publish(failsafe_flags(clock.now()));
        (void)pos.publish(position(clock.now()));
        ASSERT_TRUE(queue.run_one(clock.now()));
    };
    publish_airborne_epoch(); // Spoolup begins; attitude valid with zero thrust.
    clock.advance_us(100U);
    publish_airborne_epoch(); // Ready while land detection says the vehicle is airborne.
    ASSERT_TRUE(m.last_update_valid());

    VehicleThrustSetpoint thrust{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(to.copy(thrust, generation), shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_GT(magnitude(thrust), 0.4F);
}

TEST(PositionControlModule, CallbackRegistrationFailureFailsReadiness) {
    HostMutex data,callbacks,queue_mutex;FakeClock clock;WorkQueue queue{queue_mutex};
    Topic<VehicleLocalPosition> pos{shahbaz::msg::TopicId::VehicleLocalPosition,data,callbacks};
    Topic<TrajectorySetpoint> traj{shahbaz::msg::TopicId::TrajectorySetpoint,data,callbacks};
    Topic<ActuatorArmed> arm{shahbaz::msg::TopicId::ActuatorArmed,data,callbacks};
    Topic<VehicleLandDetected> ld{shahbaz::msg::TopicId::VehicleLandDetected,data,callbacks};
    Topic<VehicleControlMode> md{shahbaz::msg::TopicId::VehicleControlMode,data,callbacks};
    Topic<ControlAllocatorStatus> al{shahbaz::msg::TopicId::ControlAllocatorStatus,data,callbacks};
    Topic<FailsafeFlags> ff{shahbaz::msg::TopicId::FailsafeFlags,data,callbacks};
    Topic<VehicleAttitudeSetpoint> ao{shahbaz::msg::TopicId::VehicleAttitudeSetpoint,data,callbacks};
    Topic<VehicleThrustSetpoint> to{shahbaz::msg::TopicId::VehicleThrustSetpoint,data,callbacks};
    std::array<shahbaz::middleware::uorb::CallbackHandle,8U> handles{};
    for(auto& h:handles)ASSERT_EQ(pos.subscribe(&noop_topic_callback,&h,h),shahbaz::middleware::uorb::TopicStatus::Ok);
    PositionControlModule m{queue,&fake_now,&clock,pos,traj,arm,ld,md,al,ff,ao,to};
    EXPECT_FALSE(m.ready());EXPECT_EQ(m.start(),WorkQueueStatus::InvalidArgument);
}
