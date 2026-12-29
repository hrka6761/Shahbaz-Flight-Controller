/**
 * @file mc_att_control_test.cpp
 * @brief Tilt-priority attitude-control math and uORB/WorkQueue integration.
 */
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/mc_att_control/AttitudeControl.hpp"
#include "shahbaz/modules/mc_att_control/AttitudeControlModule.hpp"

namespace {

using shahbaz::math::Quatf;
using shahbaz::math::Vector3f;
using shahbaz::msg::ActuatorArmed;
using shahbaz::msg::VehicleAttitude;
using shahbaz::msg::VehicleAttitudeSetpoint;
using shahbaz::msg::VehicleControlMode;
using shahbaz::msg::VehicleRatesSetpoint;
using shahbaz::modules::mc_att_control::AttitudeControl;
using shahbaz::modules::mc_att_control::AttitudeControlModule;
using shahbaz::modules::mc_att_control::AttitudeControlModuleConfig;
using shahbaz::modules::mc_att_control::Config;
using shahbaz::platform::hrt_abstime;
using shahbaz::test::FakeClock;
using shahbaz::test::HostMutex;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;

constexpr float kPi = 3.14159265358979323846F;
constexpr float radians(const float degrees) noexcept
{
    return degrees * kPi / 180.0F;
}

VehicleAttitude make_attitude(
    const std::uint64_t timestamp_us,
    const Quatf& quaternion = {})
{
    VehicleAttitude sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.q[0U] = quaternion.w;
    sample.q[1U] = quaternion.x;
    sample.q[2U] = quaternion.y;
    sample.q[3U] = quaternion.z;
    sample.valid = true;
    return sample;
}

VehicleAttitudeSetpoint make_setpoint(
    const std::uint64_t timestamp_us,
    const Quatf& quaternion = {},
    const float yaw_rate = 0.0F)
{
    VehicleAttitudeSetpoint sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.q_d[0U] = quaternion.w;
    sample.q_d[1U] = quaternion.x;
    sample.q_d[2U] = quaternion.y;
    sample.q_d[3U] = quaternion.z;
    sample.yaw_sp_move_rate_rad_s = yaw_rate;
    sample.valid = true;
    return sample;
}

ActuatorArmed make_armed(const std::uint64_t timestamp_us, const bool armed = true)
{
    ActuatorArmed sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.armed = armed;
    sample.valid = true;
    return sample;
}

VehicleControlMode make_mode(
    const std::uint64_t timestamp_us,
    const bool attitude_enabled = true)
{
    VehicleControlMode sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.attitude_enabled = attitude_enabled;
    sample.valid = true;
    return sample;
}

hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

void noop_topic_callback(void*) noexcept {}

void publish_epoch(
    Topic<VehicleAttitude>& attitude_topic,
    Topic<VehicleAttitudeSetpoint>& setpoint_topic,
    Topic<ActuatorArmed>& armed_topic,
    Topic<VehicleControlMode>& mode_topic,
    const std::uint64_t timestamp_us,
    const Quatf& current = {},
    const Quatf& target = {},
    const bool armed = true,
    const bool attitude_enabled = true)
{
    (void)setpoint_topic.publish(make_setpoint(timestamp_us, target));
    (void)armed_topic.publish(make_armed(timestamp_us, armed));
    (void)mode_topic.publish(make_mode(timestamp_us, attitude_enabled));
    (void)attitude_topic.publish(make_attitude(timestamp_us, current));
}

float rate_norm(const VehicleRatesSetpoint& rates) noexcept
{
    return std::sqrt(rates.roll_rad_s * rates.roll_rad_s +
                     rates.pitch_rad_s * rates.pitch_rad_s +
                     rates.yaw_rad_s * rates.yaw_rad_s);
}

} // namespace

TEST(McAttControl, TwentyDegreeRollErrorProducesSameDirectionRate)
{
    Config config{};
    config.reference_frequency = 100.0F; // Keep the shaped reference near its initial attitude.
    config.rate_limit = 5.0F;
    AttitudeControl controller{config};

    const auto current = make_attitude(1000U);
    const auto target = make_setpoint(
        1000U, Quatf::from_euler(radians(20.0F), 0.0F, 0.0F));
    VehicleRatesSetpoint rates{};

    ASSERT_TRUE(controller.update(current, target, 0.01F, 1010U, rates));
    EXPECT_GT(rates.roll_rad_s, 0.0F);
    EXPECT_NEAR(rates.pitch_rad_s, 0.0F, 1.0e-5F);
    EXPECT_NEAR(rates.yaw_rad_s, 0.0F, 1.0e-5F);
    EXPECT_TRUE(rates.valid);
}

TEST(McAttControl, LargeYawErrorDoesNotReduceTiltControlAuthority)
{
    Config no_yaw{};
    no_yaw.yaw_weight = 0.0F;
    no_yaw.reference_frequency = 100.0F;
    no_yaw.rate_limit = 10.0F;
    Config weighted_yaw = no_yaw;
    weighted_yaw.yaw_weight = 0.8F;

    AttitudeControl tilt_only{no_yaw};
    AttitudeControl tilt_and_yaw{weighted_yaw};
    const Quatf target_q =
        Quatf::from_euler(radians(20.0F), radians(-10.0F), radians(120.0F));
    VehicleRatesSetpoint no_yaw_rates{};
    VehicleRatesSetpoint weighted_rates{};

    ASSERT_TRUE(tilt_only.update(
        make_attitude(1000U), make_setpoint(1000U, target_q),
        0.01F, 1000U, no_yaw_rates));
    ASSERT_TRUE(tilt_and_yaw.update(
        make_attitude(1000U), make_setpoint(1000U, target_q),
        0.01F, 1000U, weighted_rates));

    EXPECT_NEAR(weighted_rates.roll_rad_s, no_yaw_rates.roll_rad_s, 1.0e-5F);
    EXPECT_NEAR(weighted_rates.pitch_rad_s, no_yaw_rates.pitch_rad_s, 1.0e-5F);
    EXPECT_NEAR(no_yaw_rates.yaw_rad_s, 0.0F, 1.0e-5F);
    EXPECT_GT(std::fabs(weighted_rates.yaw_rad_s), 0.1F);
}

TEST(McAttControl, EquivalentQuaternionSignsHaveIdenticalRates)
{
    Config config{};
    config.reference_frequency = 100.0F;
    config.rate_limit = 4.0F;
    AttitudeControl positive{config};
    AttitudeControl negative{config};

    const Quatf current_q = Quatf::from_euler(
        radians(-15.0F), radians(8.0F), radians(35.0F));
    const Quatf target_q = Quatf::from_euler(
        radians(12.0F), radians(-6.0F), radians(-70.0F));
    Quatf negative_current = current_q;
    Quatf negative_target = target_q;
    negative_current.w = -negative_current.w;
    negative_current.x = -negative_current.x;
    negative_current.y = -negative_current.y;
    negative_current.z = -negative_current.z;
    negative_target.w = -negative_target.w;
    negative_target.x = -negative_target.x;
    negative_target.y = -negative_target.y;
    negative_target.z = -negative_target.z;

    VehicleRatesSetpoint first{};
    VehicleRatesSetpoint second{};
    ASSERT_TRUE(positive.update(
        make_attitude(1000U, current_q), make_setpoint(1000U, target_q),
        0.004F, 1000U, first));
    ASSERT_TRUE(negative.update(
        make_attitude(1000U, negative_current),
        make_setpoint(1000U, negative_target),
        0.004F, 1000U, second));

    EXPECT_NEAR(first.roll_rad_s, second.roll_rad_s, 1.0e-5F);
    EXPECT_NEAR(first.pitch_rad_s, second.pitch_rad_s, 1.0e-5F);
    EXPECT_NEAR(first.yaw_rad_s, second.yaw_rad_s, 1.0e-5F);
}

TEST(McAttControl, TotalRateRemainsWithinConfiguredLimit)
{
    Config config{};
    config.reference_frequency = 100.0F;
    config.kp = 30.0F;
    config.rate_limit = 1.0F;
    AttitudeControl controller{config};

    const Quatf large_error = Quatf::from_euler(
        radians(110.0F), radians(-80.0F), radians(170.0F));
    VehicleRatesSetpoint rates{};
    ASSERT_TRUE(controller.update(
        make_attitude(1000U),
        make_setpoint(1000U, large_error, 2.0F),
        0.01F, 1000U, rates));
    EXPECT_LE(rate_norm(rates), config.rate_limit + 1.0e-5F);
}

TEST(McAttControl, InvalidQuaternionRejectsWithoutChangingReference)
{
    Config config{};
    config.reference_frequency = 100.0F;
    AttitudeControl controller{config};
    VehicleRatesSetpoint rates{};

    ASSERT_TRUE(controller.update(
        make_attitude(1000U),
        make_setpoint(1000U, Quatf::from_euler(radians(10.0F), 0.0F, 0.0F)),
        0.01F, 1000U, rates));
    const Quatf reference_before = controller.reference();

    auto invalid_target = make_setpoint(2000U);
    invalid_target.q_d[0U] = 0.0F;
    invalid_target.q_d[1U] = 0.0F;
    invalid_target.q_d[2U] = 0.0F;
    invalid_target.q_d[3U] = 0.0F;
    EXPECT_FALSE(controller.update(
        make_attitude(2000U), invalid_target, 0.01F, 2000U, rates));
    EXPECT_FALSE(rates.valid);
    EXPECT_NEAR(controller.reference().w, reference_before.w, 1.0e-7F);
    EXPECT_NEAR(controller.reference().x, reference_before.x, 1.0e-7F);
    EXPECT_NEAR(controller.reference().y, reference_before.y, 1.0e-7F);
    EXPECT_NEAR(controller.reference().z, reference_before.z, 1.0e-7F);
}

TEST(McAttControl, NonFiniteYawFeedForwardCannotPoisonRates)
{
    AttitudeControl controller{};
    VehicleRatesSetpoint rates{};

    auto no_feedforward = make_setpoint(1000U);
    no_feedforward.yaw_sp_move_rate_rad_s =
        std::numeric_limits<float>::quiet_NaN();
    ASSERT_TRUE(controller.update(
        make_attitude(1000U), no_feedforward, 0.004F, 1000U, rates));
    EXPECT_TRUE(std::isfinite(rates.yaw_rad_s));

    auto invalid_feedforward = make_setpoint(2000U);
    invalid_feedforward.yaw_sp_move_rate_rad_s =
        std::numeric_limits<float>::infinity();
    EXPECT_FALSE(controller.update(
        make_attitude(2000U), invalid_feedforward, 0.004F, 2000U, rates));
    EXPECT_FALSE(rates.valid);
}

TEST(McAttControl, AntiparallelBodyDownAxisHasFiniteShortestTiltRotation)
{
    Config config{};
    config.reference_frequency = 100.0F;
    config.rate_limit = 5.0F;
    AttitudeControl controller{config};
    VehicleRatesSetpoint rates{};

    ASSERT_TRUE(controller.update(
        make_attitude(1000U),
        make_setpoint(1000U, Quatf::from_euler(kPi, 0.0F, 0.0F)),
        0.01F, 1000U, rates));
    EXPECT_TRUE(std::isfinite(rates.roll_rad_s));
    EXPECT_TRUE(std::isfinite(rates.pitch_rad_s));
    EXPECT_TRUE(std::isfinite(rates.yaw_rad_s));
    EXPECT_LE(rate_norm(rates), config.rate_limit + 1.0e-5F);
}

TEST(McAttControl, ReferenceModelMovesSmoothlyAndHonorsRateLimit)
{
    Config config{};
    config.reference_frequency = 6.0F;
    config.damping = 1.0F;
    config.rate_limit = 0.5F;
    AttitudeControl controller{config};
    const auto target = make_setpoint(
        1000U, Quatf::from_euler(radians(60.0F), radians(20.0F), 0.0F));
    VehicleRatesSetpoint rates{};

    float previous_reference_angle = 0.0F;
    for (std::uint64_t step = 0U; step < 100U; ++step) {
        const std::uint64_t timestamp = 1000U + step * 4000U;
        ASSERT_TRUE(controller.update(
            make_attitude(timestamp), target, 0.004F, timestamp, rates));
        EXPECT_LE(controller.reference_rate().norm(), config.rate_limit + 1.0e-5F);
        const Quatf reference = controller.reference();
        const float scalar = std::clamp(std::fabs(reference.w), 0.0F, 1.0F);
        const float angle = 2.0F * std::acos(scalar);
        EXPECT_GE(angle + 1.0e-5F, previous_reference_angle);
        previous_reference_angle = angle;
        EXPECT_LE(rate_norm(rates), config.rate_limit + 1.0e-5F);
    }
    EXPECT_GT(previous_reference_angle, radians(1.0F));
}

TEST(McAttControl, EstimatorResetDeltaIsAppliedOnlyOncePerResetEvent)
{
    Config config{};
    config.reference_frequency = 100.0F;
    AttitudeControl controller{config};
    VehicleRatesSetpoint rates{};

    ASSERT_TRUE(controller.update(
        make_attitude(1000U), make_setpoint(1000U),
        0.004F, 1000U, rates));
    const Quatf reset = Quatf::from_euler(0.0F, 0.0F, radians(30.0F));
    auto attitude = make_attitude(5000U, reset);
    attitude.delta_q_reset[0U] = reset.w;
    attitude.delta_q_reset[1U] = reset.x;
    attitude.delta_q_reset[2U] = reset.y;
    attitude.delta_q_reset[3U] = reset.z;
    ASSERT_TRUE(controller.update(
        attitude, make_setpoint(5000U, reset),
        0.004F, 5000U, rates));
    const Quatf reference_after_reset = controller.reference();

    attitude.timestamp_sample = 9000U;
    attitude.timestamp = 9000U;
    ASSERT_TRUE(controller.update(
        attitude, make_setpoint(9000U, reset),
        0.004F, 9000U, rates));
    const Quatf reference_after_repeat = controller.reference();

    EXPECT_NEAR(reference_after_repeat.w, reference_after_reset.w, 1.0e-5F);
    EXPECT_NEAR(reference_after_repeat.x, reference_after_reset.x, 1.0e-5F);
    EXPECT_NEAR(reference_after_repeat.y, reference_after_reset.y, 1.0e-5F);
    EXPECT_NEAR(reference_after_repeat.z, reference_after_reset.z, 1.0e-5F);
}

TEST(McAttControl, YawErrorIsRelativeToInitialAttitudeNotGeographicNorth)
{
    Config config{};
    config.reference_frequency = 100.0F;
    config.yaw_weight = 1.0F;
    AttitudeControl controller{config};
    const Quatf initial_heading = Quatf::from_euler(0.0F, 0.0F, radians(25.0F));
    const Quatf requested_heading = Quatf::from_euler(0.0F, 0.0F, radians(35.0F));
    VehicleRatesSetpoint rates{};

    ASSERT_TRUE(controller.update(
        make_attitude(1000U, initial_heading),
        make_setpoint(1000U, requested_heading),
        0.004F, 1000U, rates));
    // The controller sees only the 10-degree relative difference, not 35 degrees
    // relative to geographic north.
    EXPECT_GT(rates.yaw_rad_s, 0.0F);
    EXPECT_LT(rates.yaw_rad_s, config.kp * radians(20.0F));
}

TEST(McAttControl, InvalidConfigurationFailsClosed)
{
    Config config{};
    config.yaw_weight = 1.1F;
    AttitudeControl controller{config};
    EXPECT_FALSE(controller.valid_config());

    VehicleRatesSetpoint rates{};
    EXPECT_FALSE(controller.update(
        make_attitude(1000U), make_setpoint(1000U),
        0.004F, 1000U, rates));
    EXPECT_FALSE(rates.valid);
}

TEST(AttitudeControlModule, CallbackPublishesRateSetpointOnlyForArmedAttitudeMode)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(100000U);
    WorkQueue queue{queue_mutex};

    Topic<VehicleAttitude> attitude_topic{
        shahbaz::msg::TopicId::VehicleAttitude, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAttitudeSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleAttitudeSetpoint,
        topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> rates_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};

    AttitudeControlModuleConfig config{};
    config.controller.reference_frequency = 100.0F;
    config.update_interval_us = 4000U;
    AttitudeControlModule module{
        queue, &fake_now, &clock,
        attitude_topic, setpoint_topic, armed_topic, mode_topic, rates_topic, config};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    const Quatf target = Quatf::from_euler(radians(20.0F), 0.0F, 0.0F);
    publish_epoch(attitude_topic, setpoint_topic, armed_topic, mode_topic,
                  clock.now(), {}, target);
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.last_update_valid());

    VehicleRatesSetpoint rates{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(rates_topic.copy(rates, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    ASSERT_TRUE(rates.valid);
    EXPECT_GT(rates.roll_rad_s, 0.0F);
    EXPECT_EQ(rates.timestamp_sample, clock.now());
}

TEST(AttitudeControlModule, DisarmedOrDisabledModePublishesInvalidRates)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(200000U);
    WorkQueue queue{queue_mutex};

    Topic<VehicleAttitude> attitude_topic{
        shahbaz::msg::TopicId::VehicleAttitude, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAttitudeSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleAttitudeSetpoint,
        topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> rates_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};

    AttitudeControlModule module{
        queue, &fake_now, &clock,
        attitude_topic, setpoint_topic, armed_topic, mode_topic, rates_topic};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    publish_epoch(attitude_topic, setpoint_topic, armed_topic, mode_topic,
                  clock.now(), {}, {}, false, true);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());

    publish_epoch(attitude_topic, setpoint_topic, armed_topic, mode_topic,
                  clock.now(), {}, {}, true, false);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());

    VehicleRatesSetpoint rates{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(rates_topic.copy(rates, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(rates.valid);
}

TEST(AttitudeControlModule, StaleInputsExpireEvenWhenPublishersStop)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(1000U);
    WorkQueue queue{queue_mutex};

    Topic<VehicleAttitude> attitude_topic{
        shahbaz::msg::TopicId::VehicleAttitude, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAttitudeSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleAttitudeSetpoint,
        topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> rates_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};

    AttitudeControlModuleConfig config{};
    config.maximum_attitude_age_us = 100U;
    config.maximum_setpoint_age_us = 100U;
    config.maximum_arm_mode_age_us = 100U;
    config.update_interval_us = 50U;
    AttitudeControlModule module{
        queue, &fake_now, &clock,
        attitude_topic, setpoint_topic, armed_topic, mode_topic, rates_topic, config};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    publish_epoch(attitude_topic, setpoint_topic, armed_topic, mode_topic, 1000U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.last_update_valid());

    clock.advance_us(150U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());

    VehicleRatesSetpoint rates{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(rates_topic.copy(rates, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(rates.valid);
}

TEST(AttitudeControlModule, InvalidTargetProducesInvalidRatesAndRecovers)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(50000U);
    WorkQueue queue{queue_mutex};

    Topic<VehicleAttitude> attitude_topic{
        shahbaz::msg::TopicId::VehicleAttitude, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAttitudeSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleAttitudeSetpoint,
        topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> rates_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};

    AttitudeControlModuleConfig config{};
    config.controller.reference_frequency = 100.0F;
    AttitudeControlModule module{
        queue, &fake_now, &clock,
        attitude_topic, setpoint_topic, armed_topic, mode_topic, rates_topic, config};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    const Quatf target = Quatf::from_euler(radians(10.0F), 0.0F, 0.0F);
    publish_epoch(attitude_topic, setpoint_topic, armed_topic, mode_topic,
                  clock.now(), {}, target);
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.last_update_valid());

    clock.advance_us(4000U);
    auto invalid_target = make_setpoint(clock.now());
    invalid_target.q_d[0U] = 0.0F;
    invalid_target.q_d[1U] = 0.0F;
    invalid_target.q_d[2U] = 0.0F;
    invalid_target.q_d[3U] = 0.0F;
    (void)setpoint_topic.publish(invalid_target);
    (void)attitude_topic.publish(make_attitude(clock.now()));
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());

    clock.advance_us(4000U);
    (void)setpoint_topic.publish(make_setpoint(clock.now(), target));
    (void)attitude_topic.publish(make_attitude(clock.now()));
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_TRUE(module.last_update_valid());
}

TEST(AttitudeControlModule, CallbackRegistrationFailureFailsReadiness)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    WorkQueue queue{queue_mutex};

    Topic<VehicleAttitude> attitude_topic{
        shahbaz::msg::TopicId::VehicleAttitude, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAttitudeSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleAttitudeSetpoint,
        topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> rates_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};

    std::array<shahbaz::middleware::uorb::CallbackHandle, 8U> handles{};
    for (auto& handle : handles) {
        ASSERT_EQ(attitude_topic.subscribe(&noop_topic_callback, &handle, handle),
                  shahbaz::middleware::uorb::TopicStatus::Ok);
    }

    AttitudeControlModule module{
        queue, &fake_now, &clock,
        attitude_topic, setpoint_topic, armed_topic, mode_topic, rates_topic};
    EXPECT_FALSE(module.ready());
    EXPECT_EQ(module.start(), WorkQueueStatus::InvalidArgument);
}
