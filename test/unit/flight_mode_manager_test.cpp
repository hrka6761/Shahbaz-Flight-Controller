#include <array>
#include <cmath>
#include <cstdint>
#include <type_traits>
#include <gtest/gtest.h>
#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/flight_mode_manager/FlightModeManager.hpp"
#include "shahbaz/modules/flight_mode_manager/FlightModeManagerModule.hpp"

namespace {
using namespace shahbaz;
using namespace shahbaz::modules::flight_mode_manager;
using shahbaz::test::FakeClock;
using shahbaz::test::HostMutex;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;
using shahbaz::platform::hrt_abstime;
constexpr std::uint64_t kNow = 1000000U;

Input make_input(std::uint64_t now = kNow)
{
    Input i{};
    i.now_us = now;
    i.yaw_rad = 0.25F;
    i.position.timestamp = now;
    i.position.timestamp_sample = now;
    i.position.z_m = 2.0F;
    i.position.vz_m_s = 0.0F;
    i.position.hagl_m = 2.0F;
    i.position.z_valid = i.position.vz_valid = i.position.hagl_valid = true;
    i.position.valid = i.position_fresh = true;
    i.manual.timestamp = i.manual.timestamp_sample = now;
    i.manual.throttle = 0.5F;
    i.manual.valid = i.manual_fresh = true;
    i.land.timestamp = i.land.timestamp_sample = now;
    i.land.ground_contact = true;
    i.land.valid = i.land_fresh = true;
    i.link.timestamp = i.link.timestamp_sample = now;
    i.link.connected = i.link.heartbeat_valid = i.link.valid = i.link_fresh = true;
    i.link.active_client_id = 7U;
    i.link.active_client_id = 7U;
    i.status.timestamp = i.status.timestamp_sample = now;
    i.status.arming_state = msg::ArmingState::Armed;
    i.status.nav_state = msg::NavState::Manual;
    i.status.valid = i.status_fresh = true;
    return i;
}

msg::ManualControlSetpoint manual(
    std::uint64_t now, float roll, float pitch, float yaw,
    float throttle, std::uint32_t seq = 1U)
{
    msg::ManualControlSetpoint m{};
    m.timestamp = m.timestamp_sample = now;
    m.roll = roll; m.pitch = pitch; m.yaw = yaw; m.throttle = throttle;
    m.seq = seq; m.valid = true;
    return m;
}

msg::VehicleLocalPosition position(
    std::uint64_t now, float z, float vz, float hagl = 2.0F)
{
    msg::VehicleLocalPosition p{};
    p.timestamp = p.timestamp_sample = now;
    p.z_m = z; p.vz_m_s = vz; p.hagl_m = hagl;
    p.z_valid = p.vz_valid = p.hagl_valid = p.valid = true;
    return p;
}

msg::VehicleCommand command(
    std::uint64_t now, msg::VehicleCommandId id, std::uint32_t seq,
    float height = msg::kInvalidFloat)
{
    msg::VehicleCommand c{};
    c.timestamp = c.timestamp_sample = now;
    c.command = id; c.sequence = seq; c.source_client_id = 7U;
    c.param[0U] = height; c.valid = true;
    return c;
}

hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

void noop_callback(void*) noexcept {}

msg::VehicleAttitude attitude(std::uint64_t now, float yaw = 0.0F)
{
    msg::VehicleAttitude a{};
    a.timestamp = a.timestamp_sample = now;
    a.q[0U] = std::cos(yaw * 0.5F);
    a.q[1U] = 0.0F; a.q[2U] = 0.0F;
    a.q[3U] = std::sin(yaw * 0.5F);
    a.valid = true;
    return a;
}
} // namespace

TEST(FlightModeManager, ManualAltitudeClimbAndReleaseLocksNewHeight)
{
    FlightModeManager m{};
    auto i = make_input();
    i.manual = manual(kNow, 0.4F, -0.2F, 0.5F, 0.8F);
    ASSERT_TRUE(m.select(Mode::ManualAltitude, i));
    auto o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_TRUE(std::isnan(o.z_m));
    EXPECT_LT(o.vz_m_s, 0.0F);
    EXPECT_NEAR(o.tilt_x_rad, 0.14F, 1.0e-6F);
    EXPECT_NEAR(o.tilt_y_rad, -0.07F, 1.0e-6F);
    EXPECT_NEAR(o.yawspeed_rad_s, 0.4F, 1.0e-6F);

    i.now_us += 10000U;
    i.position = position(i.now_us, 1.8F, -0.1F);
    i.manual = manual(i.now_us, 0, 0, 0, 0.5F, 2U);
    o = m.update(i);
    EXPECT_NEAR(o.z_m, 1.8F, 1.0e-6F);
    EXPECT_TRUE(std::isnan(o.vz_m_s));
    i.now_us += 10000U;
    i.position = position(i.now_us, 1.7F, 0);
    i.manual = manual(i.now_us, 0, 0, 0, 0.5F, 3U);
    o = m.update(i);
    EXPECT_NEAR(o.z_m, 1.8F, 1.0e-6F);
}

TEST(FlightModeManager, LostOrStaleStickIsNeutralized)
{
    FlightModeManager m{};
    auto i = make_input();
    i.manual = manual(kNow, 0.8F, -0.5F, 0.6F, 0.9F);
    ASSERT_TRUE(m.select(Mode::ManualAltitude, i));
    ASSERT_TRUE(m.update(i).valid);
    i.now_us += 10000U;
    i.position = position(i.now_us, 1.9F, 0);
    i.manual_fresh = false;
    i.link.connected = i.link.heartbeat_valid = false;
    const auto o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_FLOAT_EQ(o.tilt_x_rad, 0);
    EXPECT_FLOAT_EQ(o.tilt_y_rad, 0);
    EXPECT_FLOAT_EQ(o.yawspeed_rad_s, 0);
    EXPECT_FLOAT_EQ(o.z_m, 1.9F);
    EXPECT_TRUE(std::isnan(o.vz_m_s));
    EXPECT_EQ(m.mode(), Mode::ManualAltitude);
}

TEST(FlightModeManager, ManualDescentUsesCrawlSpeedNearGround)
{
    FlightModeManager m{};
    auto i = make_input();
    i.position.hagl_m = 0.12F;
    i.manual = manual(kNow, 0, 0, 0, 0.0F);
    ASSERT_TRUE(m.select(Mode::ManualAltitude, i));
    const auto o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_TRUE(std::isnan(o.z_m));
    EXPECT_NEAR(o.vz_m_s, 0.10F, 1.0e-6F);
}

TEST(FlightModeManager, TakeoffRequiresExplicitCommandAndReturnsToAltitudeHold)
{
    FlightModeManager m{};
    auto i = make_input();
    auto o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_EQ(m.mode(), Mode::ManualAltitude);

    i.command = command(kNow, msg::VehicleCommandId::Takeoff, 7U, 1.5F);
    i.command_fresh = true;
    o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_EQ(m.mode(), Mode::Takeoff);
    EXPECT_NEAR(o.z_m, 0.5F, 1.0e-6F);

    i.command_fresh = false;
    i.now_us += 10000U;
    i.position = position(i.now_us, 0.55F, 0.05F);
    o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_EQ(m.mode(), Mode::ManualAltitude);
    EXPECT_NEAR(o.z_m, 0.55F, 1.0e-6F);
}

TEST(FlightModeManager, TakeoffAndFailsafeHoldPreserveEntryHeading)
{
    FlightModeManager manager{};
    auto input = make_input();
    input.command = command(kNow, msg::VehicleCommandId::Takeoff, 1U, 1.0F);
    input.command_fresh = true;
    auto output = manager.update(input);
    ASSERT_TRUE(output.valid);
    const float takeoff_yaw = output.yaw_rad;

    input.command_fresh = false;
    input.now_us += 10000U;
    input.yaw_rad = -0.5F;
    input.position = position(input.now_us, 2.0F, 0.0F);
    output = manager.update(input);
    EXPECT_FLOAT_EQ(output.yaw_rad, takeoff_yaw);

    input.status.nav_state = msg::NavState::CommsLostHold;
    input.status.failsafe = true;
    input.now_us += 10000U;
    input.yaw_rad = 1.0F;
    input.position = position(input.now_us, 2.0F, 0.0F);
    output = manager.update(input);
    ASSERT_TRUE(output.valid);
    EXPECT_EQ(manager.mode(), Mode::FailsafeHold);
    EXPECT_FLOAT_EQ(output.yaw_rad, 1.0F);

    input.now_us += 10000U;
    input.yaw_rad = -0.75F;
    input.position = position(input.now_us, 2.1F, 0.0F);
    output = manager.update(input);
    EXPECT_NEAR(output.yaw_rad, 1.0F, 1.0e-6F);
}

TEST(FlightModeManager, RejectsCommandsFromAnotherClientAndReplayedSequences)
{
    FlightModeManager manager{};
    auto input = make_input();
    input.command = command(kNow, msg::VehicleCommandId::Takeoff, 5U, 1.0F);
    input.command.source_client_id = 99U;
    input.command_fresh = true;
    auto output = manager.update(input);
    ASSERT_TRUE(output.valid);
    EXPECT_EQ(manager.mode(), Mode::ManualAltitude);

    input.command.source_client_id = input.link.active_client_id;
    output = manager.update(input);
    ASSERT_TRUE(output.valid);
    EXPECT_EQ(manager.mode(), Mode::Takeoff);

    input.now_us += 10000U;
    input.position = position(input.now_us, 2.0F, 0.0F);
    input.command = command(input.now_us, msg::VehicleCommandId::Land, 4U);
    input.command_fresh = true;
    output = manager.update(input);
    EXPECT_EQ(manager.mode(), Mode::Takeoff);
}

TEST(FlightModeManager, ExplicitLandDescendsAndSlowsNearGround)
{
    FlightModeManager m{};
    auto i = make_input();
    i.command = command(kNow, msg::VehicleCommandId::Land, 8U);
    i.command_fresh = true;
    auto o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_EQ(m.mode(), Mode::Descend);
    EXPECT_TRUE(std::isnan(o.z_m));
    EXPECT_NEAR(o.vz_m_s, 0.25F, 1.0e-6F);

    i.command_fresh = false;
    i.now_us += 10000U;
    i.position = position(i.now_us, 2.1F, 0.2F, 0.1F);
    o = m.update(i);
    EXPECT_NEAR(o.vz_m_s, 0.10F, 1.0e-6F);

    i.land.landed = true;
    i.position = position(i.now_us, 2.2F, 0, 0.05F);
    o = m.update(i);
    EXPECT_TRUE(o.valid);
    EXPECT_TRUE(m.landing_complete());
    EXPECT_NEAR(o.z_m, 2.2F, 1.0e-6F);
}

TEST(FlightModeManager, CommanderCommsLostMapsToFailsafeHoldAndHoldsAltitude)
{
    FlightModeManager m{};
    auto i = make_input();
    ASSERT_TRUE(m.update(i).valid);
    i.now_us += 10000U;
    i.status.nav_state = msg::NavState::CommsLostHold;
    i.status.failsafe = true;
    i.link.connected = i.link.heartbeat_valid = false;
    i.manual_fresh = false;
    i.position = position(i.now_us, 3.0F, 0);
    auto o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_EQ(m.mode(), Mode::FailsafeHold);
    EXPECT_NEAR(o.z_m, 3.0F, 1.0e-6F);
    EXPECT_FLOAT_EQ(o.tilt_x_rad, 0);
    EXPECT_FLOAT_EQ(o.tilt_y_rad, 0);
    i.now_us += 10000U;
    i.position = position(i.now_us, 3.4F, 0);
    o = m.update(i);
    EXPECT_NEAR(o.z_m, 3.0F, 1.0e-6F);
}

TEST(FlightModeManager, TakeoverRequiresCommanderRecoveryAndFreshManualSetpoint)
{
    FlightModeManager m{};
    auto i = make_input();
    i.status.nav_state = msg::NavState::CommsLostHold;
    i.status.failsafe = true;
    i.link.connected = i.link.heartbeat_valid = false;
    i.manual_fresh = false;
    ASSERT_TRUE(m.update(i).valid);
    ASSERT_EQ(m.mode(), Mode::FailsafeHold);

    i.now_us += 10000U;
    i.link.connected = i.link.heartbeat_valid = true;
    i.link.awaiting_takeover = true;
    i.manual_fresh = true;
    i.manual = manual(i.now_us, 0, 0, 0, 0.5F, 2U);
    i.status.timestamp = i.status.timestamp_sample = i.now_us;
    ASSERT_TRUE(m.update(i).valid);
    EXPECT_EQ(m.mode(), Mode::FailsafeHold);

    i.now_us += 10000U;
    i.link.awaiting_takeover = false;
    i.status.nav_state = msg::NavState::Manual;
    i.status.failsafe = false;
    i.position = position(i.now_us, 3.2F, 0);
    i.manual = manual(i.now_us, 0, 0, 0, 0.5F, 3U);
    const auto o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_EQ(m.mode(), Mode::ManualAltitude);
    EXPECT_NEAR(o.z_m, 3.2F, 1.0e-6F);
}

TEST(FlightModeManager, CommanderLandingStateOverridesManualForDescent)
{
    FlightModeManager m{};
    auto i = make_input();
    i.status.nav_state = msg::NavState::Landing;
    i.status.failsafe = true;
    const auto o = m.update(i);
    ASSERT_TRUE(o.valid);
    EXPECT_EQ(m.mode(), Mode::Descend);
    EXPECT_GT(o.vz_m_s, 0.0F);
}

TEST(FlightModeManager, UndefinedCommanderFaultDoesNotContinueManualControl)
{
    FlightModeManager manager;
    const Input initial = make_input();
    ASSERT_TRUE(manager.select(Mode::ManualAltitude, initial));
    ASSERT_TRUE(manager.update(initial).valid);

    Input fault = make_input(kNow + 10U);
    fault.status.failsafe = true;
    fault.status.nav_state = msg::NavState::Manual;

    const auto output = manager.update(fault);
    EXPECT_FALSE(output.valid);
    EXPECT_EQ(manager.mode(), Mode::Inactive);
}

TEST(FlightModeManager, InvalidEstimateOrDisarmFailsClosed)
{
    FlightModeManager m{};
    auto i = make_input();
    i.position.z_valid = false;
    EXPECT_FALSE(m.update(i).valid);
    EXPECT_EQ(m.mode(), Mode::Inactive);
    i = make_input();
    i.status.arming_state = msg::ArmingState::Disarmed;
    EXPECT_FALSE(m.update(i).valid);
    EXPECT_EQ(m.mode(), Mode::Inactive);
}

TEST(FlightModeManager, TaskSwitchingUsesSmallFixedUnionWithoutHeapOwnedTasks)
{
    static_assert(std::is_trivially_destructible<
        shahbaz::modules::flight_mode_manager::ManualAltitudeTask>::value, "");
    static_assert(std::is_trivially_destructible<
        shahbaz::modules::flight_mode_manager::TakeoffTask>::value, "");
    EXPECT_LE(FlightModeManager::task_storage_size(), 64U);
    FlightModeManager m{};
    const auto i = make_input();
    ASSERT_TRUE(m.select(Mode::ManualAltitude, i));
    ASSERT_TRUE(m.select(Mode::Takeoff, i));
    ASSERT_TRUE(m.select(Mode::Descend, i));
    ASSERT_TRUE(m.select(Mode::FailsafeHold, i));
    ASSERT_TRUE(m.select(Mode::ManualAltitude, i));
    EXPECT_EQ(m.mode(), Mode::ManualAltitude);
}

TEST(FlightModeManagerModule, PublishesManualAltitudeTrajectoryOnWorkQueue)
{
    HostMutex data, callbacks, queue_mutex;
    FakeClock clock;
    clock.advance_us(kNow);
    WorkQueue queue{queue_mutex};
    Topic<msg::ManualControlSetpoint> manual_topic{msg::TopicId::ManualControlSetpoint, data, callbacks};
    Topic<msg::VehicleLocalPosition> position_topic{msg::TopicId::VehicleLocalPosition, data, callbacks};
    Topic<msg::VehicleAttitude> attitude_topic{msg::TopicId::VehicleAttitude, data, callbacks};
    Topic<msg::VehicleLandDetected> land_topic{msg::TopicId::VehicleLandDetected, data, callbacks};
    Topic<msg::LinkStatus> link_topic{msg::TopicId::LinkStatus, data, callbacks};
    Topic<msg::VehicleStatus> status_topic{msg::TopicId::VehicleStatus, data, callbacks};
    Topic<msg::VehicleCommand> command_topic{msg::TopicId::VehicleCommand, data, callbacks};
    Topic<msg::TrajectorySetpoint> trajectory_topic{msg::TopicId::TrajectorySetpoint, data, callbacks};

    FlightModeManagerModuleConfig cfg{};
    cfg.manual_max_age_us = cfg.position_max_age_us = cfg.attitude_max_age_us = 10000U;
    cfg.land_max_age_us = cfg.link_max_age_us = cfg.status_max_age_us = 10000U;
    cfg.command_max_age_us = 10000U;
    cfg.update_interval_us = 4000U;
    FlightModeManagerModule module{queue, &fake_now, &clock,
        manual_topic, position_topic, attitude_topic, land_topic,
        link_topic, status_topic, command_topic, trajectory_topic, cfg};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    auto i = make_input(clock.now());
    i.manual = manual(clock.now(), 0.2F, -0.1F, 0, 0.5F);
    i.position = position(clock.now(), 2.0F, 0);
    (void)manual_topic.publish(i.manual);
    (void)position_topic.publish(i.position);
    (void)attitude_topic.publish(attitude(clock.now(), 0.25F));
    (void)land_topic.publish(i.land);
    (void)link_topic.publish(i.link);
    (void)status_topic.publish(i.status);
    (void)command_topic.publish(msg::VehicleCommand{});
    ASSERT_TRUE(queue.run_one(clock.now()));

    msg::TrajectorySetpoint trajectory{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(trajectory_topic.copy(trajectory, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(trajectory.valid);
    EXPECT_NEAR(trajectory.z_m, 2.0F, 1.0e-6F);
    EXPECT_NEAR(trajectory.tilt_x_rad, 0.07F, 1.0e-6F);
    EXPECT_NEAR(trajectory.tilt_y_rad, -0.035F, 1.0e-6F);
    EXPECT_EQ(module.mode(), Mode::ManualAltitude);
}

TEST(FlightModeManagerModule, CommanderCommsLossPublishesFailsafeAltitudeHold)
{
    HostMutex data, callbacks, queue_mutex;
    FakeClock clock;
    clock.advance_us(kNow);
    WorkQueue queue{queue_mutex};
    Topic<msg::ManualControlSetpoint> manual_topic{msg::TopicId::ManualControlSetpoint, data, callbacks};
    Topic<msg::VehicleLocalPosition> position_topic{msg::TopicId::VehicleLocalPosition, data, callbacks};
    Topic<msg::VehicleAttitude> attitude_topic{msg::TopicId::VehicleAttitude, data, callbacks};
    Topic<msg::VehicleLandDetected> land_topic{msg::TopicId::VehicleLandDetected, data, callbacks};
    Topic<msg::LinkStatus> link_topic{msg::TopicId::LinkStatus, data, callbacks};
    Topic<msg::VehicleStatus> status_topic{msg::TopicId::VehicleStatus, data, callbacks};
    Topic<msg::VehicleCommand> command_topic{msg::TopicId::VehicleCommand, data, callbacks};
    Topic<msg::TrajectorySetpoint> trajectory_topic{msg::TopicId::TrajectorySetpoint, data, callbacks};
    FlightModeManagerModule module{queue, &fake_now, &clock,
        manual_topic, position_topic, attitude_topic, land_topic,
        link_topic, status_topic, command_topic, trajectory_topic, {}};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    auto i = make_input(clock.now());
    i.position = position(clock.now(), 4.0F, 0);
    i.status.nav_state = msg::NavState::CommsLostHold;
    i.status.failsafe = true;
    i.link.connected = i.link.heartbeat_valid = false;
    (void)position_topic.publish(i.position);
    (void)attitude_topic.publish(attitude(clock.now()));
    (void)land_topic.publish(i.land);
    (void)link_topic.publish(i.link);
    (void)status_topic.publish(i.status);
    (void)command_topic.publish(msg::VehicleCommand{});
    ASSERT_TRUE(queue.run_one(clock.now()));

    msg::TrajectorySetpoint trajectory{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(trajectory_topic.copy(trajectory, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(trajectory.valid);
    EXPECT_EQ(module.mode(), Mode::FailsafeHold);
    EXPECT_NEAR(trajectory.z_m, 4.0F, 1.0e-6F);
    EXPECT_FLOAT_EQ(trajectory.tilt_x_rad, 0.0F);
    EXPECT_FLOAT_EQ(trajectory.tilt_y_rad, 0.0F);
}

TEST(FlightModeManagerModule, StalePositionPublishesInvalidTrajectory)
{
    HostMutex data, callbacks, queue_mutex;
    FakeClock clock;
    clock.advance_us(kNow);
    WorkQueue queue{queue_mutex};
    Topic<msg::ManualControlSetpoint> manual_topic{msg::TopicId::ManualControlSetpoint, data, callbacks};
    Topic<msg::VehicleLocalPosition> position_topic{msg::TopicId::VehicleLocalPosition, data, callbacks};
    Topic<msg::VehicleAttitude> attitude_topic{msg::TopicId::VehicleAttitude, data, callbacks};
    Topic<msg::VehicleLandDetected> land_topic{msg::TopicId::VehicleLandDetected, data, callbacks};
    Topic<msg::LinkStatus> link_topic{msg::TopicId::LinkStatus, data, callbacks};
    Topic<msg::VehicleStatus> status_topic{msg::TopicId::VehicleStatus, data, callbacks};
    Topic<msg::VehicleCommand> command_topic{msg::TopicId::VehicleCommand, data, callbacks};
    Topic<msg::TrajectorySetpoint> trajectory_topic{msg::TopicId::TrajectorySetpoint, data, callbacks};
    FlightModeManagerModuleConfig cfg{};
    cfg.position_max_age_us = 100U;
    cfg.update_interval_us = 50U;
    FlightModeManagerModule module{queue, &fake_now, &clock,
        manual_topic, position_topic, attitude_topic, land_topic,
        link_topic, status_topic, command_topic, trajectory_topic, cfg};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    auto i = make_input(clock.now());
    (void)manual_topic.publish(i.manual);
    (void)position_topic.publish(i.position);
    (void)attitude_topic.publish(attitude(clock.now()));
    (void)land_topic.publish(i.land);
    (void)link_topic.publish(i.link);
    (void)status_topic.publish(i.status);
    (void)command_topic.publish(msg::VehicleCommand{});
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.last_update_valid());

    clock.advance_us(150U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());
    msg::TrajectorySetpoint trajectory{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(trajectory_topic.copy(trajectory, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(trajectory.valid);
}

TEST(FlightModeManagerModule, CallbackRegistrationFailureFailsReadiness)
{
    HostMutex data, callbacks, queue_mutex;
    FakeClock clock;
    WorkQueue queue{queue_mutex};
    Topic<msg::ManualControlSetpoint> manual_topic{msg::TopicId::ManualControlSetpoint, data, callbacks};
    Topic<msg::VehicleLocalPosition> position_topic{msg::TopicId::VehicleLocalPosition, data, callbacks};
    Topic<msg::VehicleAttitude> attitude_topic{msg::TopicId::VehicleAttitude, data, callbacks};
    Topic<msg::VehicleLandDetected> land_topic{msg::TopicId::VehicleLandDetected, data, callbacks};
    Topic<msg::LinkStatus> link_topic{msg::TopicId::LinkStatus, data, callbacks};
    Topic<msg::VehicleStatus> status_topic{msg::TopicId::VehicleStatus, data, callbacks};
    Topic<msg::VehicleCommand> command_topic{msg::TopicId::VehicleCommand, data, callbacks};
    Topic<msg::TrajectorySetpoint> trajectory_topic{msg::TopicId::TrajectorySetpoint, data, callbacks};

    std::array<shahbaz::middleware::uorb::CallbackHandle, 8U> handles{};
    for (auto& handle : handles) {
        ASSERT_EQ(position_topic.subscribe(&noop_callback, &handle, handle),
                  shahbaz::middleware::uorb::TopicStatus::Ok);
    }
    FlightModeManagerModule module{queue, &fake_now, &clock,
        manual_topic, position_topic, attitude_topic, land_topic,
        link_topic, status_topic, command_topic, trajectory_topic, {}};
    EXPECT_FALSE(module.ready());
    EXPECT_EQ(module.start(), WorkQueueStatus::InvalidArgument);
}
