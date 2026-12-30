/**
 * @file main_app_work_items_test.cpp
 * @brief Host tests for the T8.5 application composition adapters.
 */
#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "ControlAllocatorWorkItem.hpp"
#include "ManualControlWorkItem.hpp"
#include "VehicleControlModeWorkItem.hpp"

namespace {
using namespace shahbaz;
using middleware::uorb::Topic;
using middleware::uorb::Subscription;
using middleware::work_queue::WorkQueue;
using middleware::work_queue::WorkQueueStatus;
using test::FakeClock;
using test::HostMutex;

platform::hrt_abstime now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

msg::VehicleLocalPosition make_position(std::uint64_t t)
{
    msg::VehicleLocalPosition p{};
    p.timestamp = p.timestamp_sample = t;
    p.z_m = 1.0F;
    p.vz_m_s = 0.0F;
    p.hagl_m = 1.0F;
    p.z_valid = p.vz_valid = p.hagl_valid = p.valid = true;
    return p;
}

msg::VehicleAttitude make_attitude(std::uint64_t t)
{
    msg::VehicleAttitude a{};
    a.timestamp = a.timestamp_sample = t;
    a.q[0U] = 1.0F;
    a.q[1U] = a.q[2U] = a.q[3U] = 0.0F;
    a.valid = true;
    return a;
}

msg::LinkStatus make_link(std::uint64_t t)
{
    msg::LinkStatus link{};
    link.timestamp = link.timestamp_sample = t;
    link.active_client_id = 7U;
    link.control_lease_generation = 1U;
    link.connected = link.heartbeat_valid = link.valid = true;
    return link;
}

} // namespace

TEST(ManualControlWorkItem, PublishesOnlyFreshAuthenticatedInputAndExpiresIt)
{
    FakeClock clock;
    clock.advance_us(1000000U);
    HostMutex queue_mutex;
    HostMutex data_mutex;
    HostMutex callback_mutex;
    WorkQueue queue{queue_mutex};

    Topic<msg::ManualControlInput> input{
        msg::TopicId::ManualControlInput, data_mutex, callback_mutex};
    Topic<msg::LinkStatus> link{
        msg::TopicId::LinkStatus, data_mutex, callback_mutex};
    Topic<msg::ManualControlSetpoint> output{
        msg::TopicId::ManualControlSetpoint, data_mutex, callback_mutex};

    Subscription<msg::ManualControlSetpoint> result{output};
    app::ManualControlWorkItem work{queue, &now, &clock, input, link, output};
    ASSERT_EQ(work.start(), WorkQueueStatus::Ok);

    const auto t = clock.now();
    auto owner = make_link(t);
    ASSERT_NE(link.publish(owner), 0U);

    msg::ManualControlInput stick{};
    stick.timestamp = stick.timestamp_sample = t;
    stick.client_id = owner.active_client_id;
    stick.seq = 1U;
    stick.roll = 0.5F;
    stick.pitch = -0.25F;
    stick.yaw = 0.0F;
    stick.throttle = 0.5F;
    stick.valid = true;
    ASSERT_NE(input.publish(stick), 0U);

    ASSERT_TRUE(queue.run_one(t));
    msg::ManualControlSetpoint accepted{};
    ASSERT_TRUE(result.update(accepted));
    EXPECT_TRUE(accepted.valid);
    EXPECT_EQ(accepted.seq, stick.seq);
    EXPECT_GT(accepted.roll, 0.0F);

    clock.advance_us(300000U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    msg::ManualControlSetpoint expired{};
    ASSERT_TRUE(result.update(expired));
    EXPECT_FALSE(expired.valid);
    EXPECT_FALSE(work.last_update_valid());
    EXPECT_EQ(work.stop(), WorkQueueStatus::Ok);
}

TEST(ControlAllocatorWorkItem, ProducesOnlyFreshArmedCommandsAndResetsOnDisarm)
{
    FakeClock clock;
    clock.advance_us(1000000U);
    HostMutex queue_mutex;
    HostMutex data_mutex;
    HostMutex callback_mutex;
    WorkQueue queue{queue_mutex};

    Topic<msg::VehicleTorqueSetpoint> torque{
        msg::TopicId::VehicleTorqueSetpoint, data_mutex, callback_mutex};
    Topic<msg::VehicleThrustSetpoint> thrust{
        msg::TopicId::VehicleThrustSetpoint, data_mutex, callback_mutex};
    Topic<msg::ActuatorArmed> armed{
        msg::TopicId::ActuatorArmed, data_mutex, callback_mutex};
    Topic<msg::ActuatorMotors> motors{
        msg::TopicId::ActuatorMotors, data_mutex, callback_mutex};
    Topic<msg::ControlAllocatorStatus> status{
        msg::TopicId::ControlAllocatorStatus, data_mutex, callback_mutex};

    Subscription<msg::ActuatorMotors> motors_result{motors};
    Subscription<msg::ControlAllocatorStatus> status_result{status};
    app::ControlAllocatorWorkItem work{
        queue, &now, &clock, torque, thrust, armed, motors, status};
    ASSERT_EQ(work.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    const auto t = clock.now();
    msg::ActuatorArmed armed_state{};
    armed_state.timestamp = armed_state.timestamp_sample = t;
    armed_state.armed = armed_state.valid = true;
    ASSERT_NE(armed.publish(armed_state), 0U);

    msg::VehicleTorqueSetpoint torque_command{};
    torque_command.timestamp = torque_command.timestamp_sample = t;
    torque_command.valid = true;
    torque_command.xyz[0U] = 0.0F;
    torque_command.xyz[1U] = 0.0F;
    torque_command.xyz[2U] = 0.0F;
    ASSERT_NE(torque.publish(torque_command), 0U);

    msg::VehicleThrustSetpoint thrust_command{};
    thrust_command.timestamp = thrust_command.timestamp_sample = t;
    thrust_command.xyz[0U] = 0.0F;
    thrust_command.xyz[1U] = 0.0F;
    thrust_command.xyz[2U] = -0.5F;
    thrust_command.valid = true;
    ASSERT_NE(thrust.publish(thrust_command), 0U);

    ASSERT_TRUE(queue.run_one(t));
    msg::ActuatorMotors accepted_motors{};
    msg::ControlAllocatorStatus accepted_status{};
    ASSERT_TRUE(motors_result.update(accepted_motors));
    ASSERT_TRUE(status_result.update(accepted_status));
    EXPECT_TRUE(accepted_motors.valid);
    EXPECT_TRUE(accepted_status.valid);
    EXPECT_NEAR(accepted_status.achieved_thrust, 0.5F, 1.0e-5F);

    clock.advance_us(60000U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    msg::ActuatorMotors stale_motors{};
    msg::ControlAllocatorStatus stale_status{};
    ASSERT_TRUE(motors_result.update(stale_motors));
    ASSERT_TRUE(status_result.update(stale_status));
    EXPECT_FALSE(stale_motors.valid);
    EXPECT_FALSE(stale_status.valid);

    const auto disarm_time = clock.now();
    armed_state.timestamp = armed_state.timestamp_sample = disarm_time;
    armed_state.armed = false;
    ASSERT_NE(armed.publish(armed_state), 0U);
    ASSERT_TRUE(queue.run_one(disarm_time));
    msg::ActuatorMotors disarmed_motors{};
    msg::ControlAllocatorStatus disarmed_status{};
    ASSERT_TRUE(motors_result.update(disarmed_motors));
    ASSERT_TRUE(status_result.update(disarmed_status));
    EXPECT_FALSE(disarmed_motors.valid);
    EXPECT_TRUE(disarmed_status.valid);
    EXPECT_FLOAT_EQ(disarmed_status.achieved_thrust, 0.0F);
    EXPECT_EQ(work.stop(), WorkQueueStatus::Ok);
}

TEST(VehicleControlModeWorkItem, KeepsStabilizationForFailsafeHoldButDisablesSticks)
{
    FakeClock clock;
    clock.advance_us(1000000U);
    HostMutex queue_mutex;
    HostMutex data_mutex;
    HostMutex callback_mutex;
    WorkQueue queue{queue_mutex};

    Topic<msg::ManualControlSetpoint> manual{
        msg::TopicId::ManualControlSetpoint, data_mutex, callback_mutex};
    Topic<msg::VehicleLocalPosition> position{
        msg::TopicId::VehicleLocalPosition, data_mutex, callback_mutex};
    Topic<msg::VehicleAttitude> attitude{
        msg::TopicId::VehicleAttitude, data_mutex, callback_mutex};
    Topic<msg::VehicleLandDetected> land{
        msg::TopicId::VehicleLandDetected, data_mutex, callback_mutex};
    Topic<msg::LinkStatus> link{
        msg::TopicId::LinkStatus, data_mutex, callback_mutex};
    Topic<msg::VehicleStatus> status{
        msg::TopicId::VehicleStatus, data_mutex, callback_mutex};
    Topic<msg::VehicleCommand> command{
        msg::TopicId::VehicleCommand, data_mutex, callback_mutex};
    Topic<msg::TrajectorySetpoint> trajectory{
        msg::TopicId::TrajectorySetpoint, data_mutex, callback_mutex};
    Topic<msg::ActuatorArmed> armed{
        msg::TopicId::ActuatorArmed, data_mutex, callback_mutex};
    Topic<msg::VehicleControlMode> control_mode{
        msg::TopicId::VehicleControlMode, data_mutex, callback_mutex};

    Subscription<msg::VehicleControlMode> mode_result{control_mode};
    modules::flight_mode_manager::FlightModeManagerModule flight_modes{
        queue, &now, &clock, manual, position, attitude, land, link, status,
        command, trajectory, {}};
    app::VehicleControlModeWorkItem mode_work{
        queue, &now, &clock, flight_modes, status, armed, trajectory, link,
        control_mode};

    const auto t = clock.now();
    auto m = make_link(t);
    auto stick = msg::ManualControlSetpoint{};
    stick.timestamp = stick.timestamp_sample = t;
    stick.seq = 1U;
    stick.throttle = 0.5F;
    stick.valid = true;
    auto p = make_position(t);
    auto a = make_attitude(t);
    auto l = msg::VehicleLandDetected{};
    l.timestamp = l.timestamp_sample = t;
    l.valid = true;
    auto v = msg::VehicleStatus{};
    v.timestamp = v.timestamp_sample = t;
    v.arming_state = msg::ArmingState::Armed;
    v.nav_state = msg::NavState::Manual;
    v.valid = true;
    auto arm = msg::ActuatorArmed{};
    arm.timestamp = arm.timestamp_sample = t;
    arm.armed = arm.valid = true;

    ASSERT_NE(manual.publish(stick), 0U);
    ASSERT_NE(position.publish(p), 0U);
    ASSERT_NE(attitude.publish(a), 0U);
    ASSERT_NE(land.publish(l), 0U);
    ASSERT_NE(link.publish(m), 0U);
    ASSERT_NE(status.publish(v), 0U);
    ASSERT_NE(armed.publish(arm), 0U);
    ASSERT_EQ(flight_modes.start(), WorkQueueStatus::Ok);
    ASSERT_EQ(mode_work.start(), WorkQueueStatus::Ok);

    ASSERT_TRUE(queue.run_one(t)); // FlightModeManager produces ManualAltitude trajectory.
    ASSERT_TRUE(queue.run_one(t)); // VehicleControlMode consumes the selected task.
    msg::VehicleControlMode manual_mode{};
    ASSERT_TRUE(mode_result.update(manual_mode));
    EXPECT_TRUE(manual_mode.valid);
    EXPECT_TRUE(manual_mode.manual_enabled);
    EXPECT_TRUE(manual_mode.attitude_enabled);
    EXPECT_TRUE(manual_mode.rates_enabled);
    EXPECT_TRUE(manual_mode.altitude_enabled);

    clock.advance_us(10000U);
    v.timestamp = v.timestamp_sample = clock.now();
    v.nav_state = msg::NavState::CommsLostHold;
    v.failsafe = true;
    ASSERT_NE(status.publish(v), 0U);
    ASSERT_TRUE(queue.run_one(clock.now())); // FailsafeHold transition.
    ASSERT_TRUE(queue.run_one(clock.now())); // Mode adapter refresh.

    msg::VehicleControlMode failsafe_mode{};
    ASSERT_TRUE(mode_result.update(failsafe_mode));
    EXPECT_TRUE(failsafe_mode.valid);
    EXPECT_FALSE(failsafe_mode.manual_enabled);
    EXPECT_TRUE(failsafe_mode.attitude_enabled);
    EXPECT_TRUE(failsafe_mode.rates_enabled);
    EXPECT_TRUE(failsafe_mode.altitude_enabled);

    clock.advance_us(10000U);
    v.timestamp = v.timestamp_sample = clock.now();
    v.nav_state = msg::NavState::Manual;
    v.failsafe = true; // Undefined critical fault has no defined stick-control response.
    ASSERT_NE(status.publish(v), 0U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(queue.run_one(clock.now()));
    msg::VehicleControlMode unknown_fault_mode{};
    ASSERT_TRUE(mode_result.update(unknown_fault_mode));
    EXPECT_FALSE(unknown_fault_mode.valid);
    EXPECT_FALSE(unknown_fault_mode.attitude_enabled);
    EXPECT_FALSE(unknown_fault_mode.rates_enabled);
    EXPECT_FALSE(unknown_fault_mode.altitude_enabled);

    EXPECT_EQ(mode_work.stop(), WorkQueueStatus::Ok);
    EXPECT_EQ(flight_modes.stop(), WorkQueueStatus::Ok);
}
