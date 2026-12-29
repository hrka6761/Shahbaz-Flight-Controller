/**
 * @file land_detector_test.cpp
 * @brief Unit and uORB/WorkQueue integration tests for landing detection.
 */
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/land_detector/LandDetector.hpp"
#include "shahbaz/modules/land_detector/LandDetectorModule.hpp"

namespace {

using shahbaz::msg::ControlAllocatorStatus;
using shahbaz::msg::DistanceSensor;
using shahbaz::msg::SensorCombined;
using shahbaz::msg::VehicleLandDetected;
using shahbaz::msg::VehicleLocalPosition;
using shahbaz::modules::land_detector::Config;
using shahbaz::modules::land_detector::Input;
using shahbaz::modules::land_detector::LandDetectorModule;
using shahbaz::modules::land_detector::LandDetectorModuleConfig;
using shahbaz::modules::land_detector::MulticopterLandDetector;
using shahbaz::platform::hrt_abstime;
using shahbaz::test::FakeClock;
using shahbaz::test::HostMutex;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;

constexpr float kGravity = 9.80665F;

Input make_input(
    const std::uint64_t timestamp_us,
    const float thrust = 0.01F,
    const bool tof_valid = true,
    const float hagl_m = 0.10F,
    const float vz_m_s = 0.0F,
    const float rate_norm = 0.0F,
    const float accel_norm = kGravity)
{
    Input input{};
    input.timestamp_sample = timestamp_us;
    input.vz_m_s = vz_m_s;
    input.thrust = thrust;
    input.rate_norm = rate_norm;
    input.accel_norm = accel_norm;
    input.hagl_m = tof_valid ? hagl_m : shahbaz::msg::kInvalidFloat;
    input.valid = true;
    input.tof_valid = tof_valid;
    return input;
}

SensorCombined make_imu(const std::uint64_t timestamp_us)
{
    SensorCombined input{};
    input.timestamp = timestamp_us;
    input.timestamp_sample = timestamp_us;
    input.gyro_rad[0U] = 0.0F;
    input.gyro_rad[1U] = 0.0F;
    input.gyro_rad[2U] = 0.0F;
    input.accel_m_s2[0U] = 0.0F;
    input.accel_m_s2[1U] = 0.0F;
    input.accel_m_s2[2U] = -kGravity;
    input.valid_flags = 0x03U;
    input.valid = true;
    return input;
}

VehicleLocalPosition make_position(
    const std::uint64_t timestamp_us,
    const float vz_m_s = 0.0F,
    const float hagl_m = 0.10F,
    const bool hagl_valid = true)
{
    VehicleLocalPosition input{};
    input.timestamp = timestamp_us;
    input.timestamp_sample = timestamp_us;
    input.vz_m_s = vz_m_s;
    input.hagl_m = hagl_valid ? hagl_m : shahbaz::msg::kInvalidFloat;
    input.vz_valid = true;
    input.z_valid = true;
    input.hagl_valid = hagl_valid;
    input.valid = true;
    return input;
}

ControlAllocatorStatus make_thrust(
    const std::uint64_t timestamp_us,
    const float achieved_thrust = 0.01F)
{
    ControlAllocatorStatus input{};
    input.timestamp = timestamp_us;
    input.timestamp_sample = timestamp_us;
    input.achieved_thrust = achieved_thrust;
    input.valid = true;
    return input;
}

DistanceSensor make_range(
    const std::uint64_t timestamp_us,
    const bool valid = true,
    const std::uint8_t quality = 100U,
    const float distance_m = 0.10F)
{
    DistanceSensor input{};
    input.timestamp = timestamp_us;
    input.timestamp_sample = timestamp_us;
    input.current_distance_m = distance_m;
    input.min_distance_m = 0.05F;
    input.max_distance_m = 2.00F;
    input.signal_quality = quality;
    input.range_status = valid ? 0U : 1U;
    input.valid = valid;
    return input;
}

hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

void noop_topic_callback(void*) noexcept {}

} // namespace

TEST(LandDetector, UsesExactSequentialHysteresisBoundaries)
{
    Config config{};
    config.contact_us = 100U;
    config.maybe_landed_us = 200U;
    config.landed_us = 300U;
    config.freefall_us = 100U;
    MulticopterLandDetector detector{config};
    ASSERT_TRUE(detector.valid_config());

    EXPECT_FALSE(detector.update(make_input(10U), 10U).ground_contact);
    EXPECT_FALSE(detector.update(make_input(109U), 109U).ground_contact);

    auto output = detector.update(make_input(110U), 110U);
    ASSERT_TRUE(output.valid);
    EXPECT_TRUE(output.ground_contact);
    EXPECT_FALSE(output.maybe_landed);
    EXPECT_FALSE(output.landed);

    output = detector.update(make_input(309U), 309U);
    EXPECT_TRUE(output.ground_contact);
    EXPECT_FALSE(output.maybe_landed);
    EXPECT_FALSE(output.landed);

    output = detector.update(make_input(310U), 310U);
    EXPECT_TRUE(output.maybe_landed);
    EXPECT_FALSE(output.landed);

    output = detector.update(make_input(609U), 609U);
    EXPECT_TRUE(output.maybe_landed);
    EXPECT_FALSE(output.landed);

    output = detector.update(make_input(610U), 610U);
    EXPECT_TRUE(output.ground_contact);
    EXPECT_TRUE(output.maybe_landed);
    EXPECT_TRUE(output.landed);
}

TEST(LandDetector, StableHoverForThirtySecondsNeverReportsLanding)
{
    MulticopterLandDetector detector{};
    VehicleLandDetected output{};

    for (std::uint64_t timestamp = 0U; timestamp <= 30000000U; timestamp += 4000U) {
        output = detector.update(
            make_input(timestamp, 0.50F, true, 0.10F, 0.0F, 0.0F, kGravity),
            timestamp);
        ASSERT_TRUE(output.valid);
        EXPECT_FALSE(output.ground_contact);
        EXPECT_FALSE(output.maybe_landed);
        EXPECT_FALSE(output.landed);
    }
}

TEST(LandDetector, MissingTofUsesLongerContactConfirmation)
{
    Config config{};
    config.contact_us = 100U;
    config.contact_without_tof_us = 500U;
    config.maybe_landed_us = 100U;
    config.landed_us = 100U;
    MulticopterLandDetector detector{config};

    EXPECT_FALSE(detector.update(make_input(0U, 0.01F, false), 0U).ground_contact);
    EXPECT_FALSE(detector.update(make_input(499U, 0.01F, false), 499U).ground_contact);
    const auto output = detector.update(make_input(500U, 0.01F, false), 500U);
    EXPECT_TRUE(output.valid);
    EXPECT_TRUE(output.ground_contact);
}

TEST(LandDetector, ValidTofMustConfirmNearGround)
{
    Config config{};
    config.contact_us = 100U;
    MulticopterLandDetector detector{config};

    for (std::uint64_t timestamp = 0U; timestamp <= 1000U; timestamp += 100U) {
        const auto output = detector.update(
            make_input(timestamp, 0.01F, true, 0.50F), timestamp);
        EXPECT_FALSE(output.ground_contact);
        EXPECT_FALSE(output.maybe_landed);
        EXPECT_FALSE(output.landed);
    }
}

TEST(LandDetector, ToFLossRestartsContactWithTheLongerDwell)
{
    Config config{};
    config.contact_us = 100U;
    config.contact_without_tof_us = 500U;
    MulticopterLandDetector detector{config};

    EXPECT_FALSE(detector.update(make_input(0U), 0U).ground_contact);
    EXPECT_FALSE(detector.update(make_input(50U, 0.01F, false), 50U).ground_contact);
    EXPECT_FALSE(detector.update(make_input(549U, 0.01F, false), 549U).ground_contact);
    EXPECT_TRUE(detector.update(make_input(550U, 0.01F, false), 550U).ground_contact);
}

TEST(LandDetector, BriefRotationDisturbanceResetsMaybeLandedAndLandedTimers)
{
    Config config{};
    config.contact_us = 100U;
    config.maybe_landed_us = 200U;
    config.landed_us = 300U;
    MulticopterLandDetector detector{config};

    EXPECT_FALSE(detector.update(make_input(0U), 0U).ground_contact);
    EXPECT_TRUE(detector.update(make_input(100U), 100U).ground_contact);
    EXPECT_TRUE(detector.update(make_input(300U), 300U).maybe_landed);

    auto output = detector.update(make_input(350U, 0.01F, true, 0.10F,
                                              0.0F, 0.20F), 350U);
    EXPECT_TRUE(output.ground_contact);
    EXPECT_FALSE(output.maybe_landed);
    EXPECT_FALSE(output.landed);

    EXPECT_FALSE(detector.update(make_input(450U), 450U).maybe_landed);
    EXPECT_FALSE(detector.update(make_input(649U), 649U).maybe_landed);
    EXPECT_TRUE(detector.update(make_input(650U), 650U).maybe_landed);
    EXPECT_FALSE(detector.update(make_input(949U), 949U).landed);
    EXPECT_TRUE(detector.update(make_input(950U), 950U).landed);
}

TEST(LandDetector, FreefallIsIndependentFromTheLandingStateMachine)
{
    Config config{};
    config.freefall_us = 100U;
    MulticopterLandDetector detector{config};

    auto input = make_input(0U, 0.80F, false, 0.0F, 0.0F, 0.30F, 0.10F);
    EXPECT_FALSE(detector.update(input, 0U).freefall);

    input = make_input(99U, 0.80F, false, 0.0F, 0.0F, 0.30F, 0.10F);
    auto output = detector.update(input, 99U);
    EXPECT_FALSE(output.freefall);
    EXPECT_FALSE(output.ground_contact);

    input = make_input(100U, 0.80F, false, 0.0F, 0.0F, 0.30F, 0.10F);
    output = detector.update(input, 100U);
    EXPECT_TRUE(output.freefall);
    EXPECT_FALSE(output.ground_contact);
    EXPECT_FALSE(output.maybe_landed);
    EXPECT_FALSE(output.landed);
}

TEST(LandDetector, ConfirmedFreefallCannotBecomeGroundContactAtApogee)
{
    Config config{};
    config.contact_us = 100U;
    config.contact_without_tof_us = 200U;
    config.maybe_landed_us = 100U;
    config.landed_us = 100U;
    config.freefall_us = 100U;
    MulticopterLandDetector detector{config};

    EXPECT_FALSE(detector.update(
        make_input(0U, 0.01F, false, 0.0F, 0.0F, 0.0F, 0.1F), 0U).freefall);
    auto output = detector.update(
        make_input(100U, 0.01F, false, 0.0F, 0.0F, 0.0F, 0.1F), 100U);
    EXPECT_TRUE(output.freefall);
    EXPECT_FALSE(output.ground_contact);
    EXPECT_FALSE(output.maybe_landed);
    EXPECT_FALSE(output.landed);

    output = detector.update(
        make_input(500U, 0.01F, false, 0.0F, 0.0F, 0.0F, 0.1F), 500U);
    EXPECT_TRUE(output.freefall);
    EXPECT_FALSE(output.ground_contact);
    EXPECT_FALSE(output.landed);

    // Once specific force returns to normal, a new no-ToF contact dwell starts.
    output = detector.update(make_input(600U, 0.01F, false), 600U);
    EXPECT_FALSE(output.freefall);
    EXPECT_FALSE(output.ground_contact);
    EXPECT_FALSE(detector.update(make_input(799U, 0.01F, false), 799U).ground_contact);
    EXPECT_TRUE(detector.update(make_input(800U, 0.01F, false), 800U).ground_contact);
}

TEST(LandDetector, StaleAndFutureInputsClearEveryState)
{
    Config config{};
    config.max_age_us = 100U;
    config.contact_us = 100U;
    MulticopterLandDetector detector{config};

    auto output = detector.update(make_input(1000U), 1000U);
    ASSERT_TRUE(output.valid);
    output = detector.update(make_input(1001U), 1102U);
    EXPECT_FALSE(output.valid);
    EXPECT_FALSE(output.ground_contact);
    EXPECT_FALSE(output.maybe_landed);
    EXPECT_FALSE(output.landed);
    EXPECT_FALSE(output.freefall);

    output = detector.update(make_input(1200U), 1100U);
    EXPECT_FALSE(output.valid);
    EXPECT_FALSE(output.ground_contact);
}

TEST(LandDetector, DuplicateSamplesDoNotAdvanceHysteresis)
{
    Config config{};
    config.contact_us = 100U;
    config.max_age_us = 1000U;
    MulticopterLandDetector detector{config};

    EXPECT_FALSE(detector.update(make_input(1000U), 1000U).ground_contact);
    EXPECT_FALSE(detector.update(make_input(1000U), 1050U).ground_contact);
    EXPECT_FALSE(detector.update(make_input(1099U), 1099U).ground_contact);
    EXPECT_TRUE(detector.update(make_input(1100U), 1100U).ground_contact);
}

TEST(LandDetector, OutOfOrderSampleFailsClosedAndRestartsTheStateMachine)
{
    Config config{};
    config.contact_us = 100U;
    MulticopterLandDetector detector{config};

    EXPECT_FALSE(detector.update(make_input(1000U), 1000U).ground_contact);
    EXPECT_TRUE(detector.update(make_input(1100U), 1100U).ground_contact);

    auto output = detector.update(make_input(1050U), 1200U);
    EXPECT_FALSE(output.valid);
    EXPECT_FALSE(output.ground_contact);

    output = detector.update(make_input(1300U), 1300U);
    EXPECT_FALSE(output.ground_contact);
}

TEST(LandDetector, RejectsInvalidConfigurationAndNonFiniteMeasurements)
{
    Config invalid_config{};
    invalid_config.max_thrust_landed = 0.50F;
    MulticopterLandDetector invalid_detector{invalid_config};
    EXPECT_FALSE(invalid_detector.valid_config());
    EXPECT_FALSE(invalid_detector.update(make_input(100U), 100U).valid);

    MulticopterLandDetector detector{};
    auto invalid_input = make_input(100U);
    invalid_input.thrust = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(detector.update(invalid_input, 100U).valid);

    auto invalid_tof = make_input(200U);
    invalid_tof.hagl_m = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(detector.update(invalid_tof, 200U).valid);
}

TEST(LandDetector, ZeroTimestampIsAValidClockEpoch)
{
    Config config{};
    config.contact_us = 100U;
    MulticopterLandDetector detector{config};

    EXPECT_FALSE(detector.update(make_input(0U), 0U).ground_contact);
    EXPECT_FALSE(detector.update(make_input(99U), 99U).ground_contact);
    EXPECT_TRUE(detector.update(make_input(100U), 100U).ground_contact);
}

TEST(LandDetectorModule, SubscribesRunsAndPublishesTheLandingState)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(1000U);
    WorkQueue flight_control_queue{queue_mutex};

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLocalPosition> position_topic{
        shahbaz::msg::TopicId::VehicleLocalPosition, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> thrust_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus,
        topic_data_mutex, topic_callback_mutex};
    Topic<DistanceSensor> range_topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> output_topic{
        shahbaz::msg::TopicId::VehicleLandDetected,
        topic_data_mutex, topic_callback_mutex};

    LandDetectorModuleConfig config{};
    config.detector.contact_us = 100U;
    config.detector.maybe_landed_us = 200U;
    config.detector.landed_us = 300U;
    config.detector.contact_without_tof_us = 500U;
    config.max_core_source_skew_us = 1000U;

    LandDetectorModule module{
        flight_control_queue, &fake_now, &clock,
        imu_topic, position_topic, thrust_topic, range_topic, output_topic,
        config};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(flight_control_queue.run_one(clock.now()));

    auto publish_epoch = [&](const std::uint64_t timestamp_us) {
        clock.advance_us(timestamp_us - clock.now());
        EXPECT_EQ(imu_topic.publish(make_imu(timestamp_us)), 1U);
        EXPECT_EQ(position_topic.publish(make_position(timestamp_us)), 1U);
        EXPECT_EQ(thrust_topic.publish(make_thrust(timestamp_us)), 1U);
        EXPECT_EQ(range_topic.publish(make_range(timestamp_us)), 1U);
        ASSERT_TRUE(flight_control_queue.run_one(clock.now()));
    };

    publish_epoch(1000U);
    EXPECT_TRUE(module.last_update_valid());

    publish_epoch(1100U);
    publish_epoch(1300U);
    publish_epoch(1600U);

    VehicleLandDetected output{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(output_topic.copy(output, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(output.valid);
    EXPECT_TRUE(output.ground_contact);
    EXPECT_TRUE(output.maybe_landed);
    EXPECT_TRUE(output.landed);
    EXPECT_FALSE(output.freefall);
    EXPECT_EQ(output.timestamp_sample, 1600U);
}

TEST(LandDetectorModule, StalePositionPublishesInvalidInsteadOfRetainingLanded)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(1000U);
    WorkQueue queue{queue_mutex};

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLocalPosition> position_topic{
        shahbaz::msg::TopicId::VehicleLocalPosition, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> thrust_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus,
        topic_data_mutex, topic_callback_mutex};
    Topic<DistanceSensor> range_topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> output_topic{
        shahbaz::msg::TopicId::VehicleLandDetected,
        topic_data_mutex, topic_callback_mutex};

    LandDetectorModuleConfig config{};
    config.max_position_age_us = 100U;
    config.max_core_source_skew_us = 10000U;
    LandDetectorModule module{
        queue, &fake_now, &clock,
        imu_topic, position_topic, thrust_topic, range_topic, output_topic,
        config};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    (void)imu_topic.publish(make_imu(1000U));
    (void)position_topic.publish(make_position(1000U));
    (void)thrust_topic.publish(make_thrust(1000U));
    (void)range_topic.publish(make_range(1000U));
    ASSERT_TRUE(queue.run_one(clock.now()));

    clock.advance_us(200U);
    (void)imu_topic.publish(make_imu(1200U));
    (void)thrust_topic.publish(make_thrust(1200U));
    // Keep the position snapshot at t=1000 us, beyond its 100 us timeout.
    ASSERT_TRUE(queue.run_one(clock.now()));

    VehicleLandDetected output{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(output_topic.copy(output, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(output.valid);
    EXPECT_FALSE(output.ground_contact);
    EXPECT_FALSE(output.maybe_landed);
    EXPECT_FALSE(output.landed);
}

TEST(LandDetectorModule, RejectsMissingOrPoorQualityTofAndUsesFallback)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(1000U);
    WorkQueue queue{queue_mutex};

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLocalPosition> position_topic{
        shahbaz::msg::TopicId::VehicleLocalPosition, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> thrust_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus,
        topic_data_mutex, topic_callback_mutex};
    Topic<DistanceSensor> range_topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> output_topic{
        shahbaz::msg::TopicId::VehicleLandDetected,
        topic_data_mutex, topic_callback_mutex};

    LandDetectorModuleConfig config{};
    config.detector.contact_us = 100U;
    config.detector.contact_without_tof_us = 500U;
    config.detector.maybe_landed_us = 100U;
    config.detector.landed_us = 100U;
    config.max_core_source_skew_us = 10000U;
    LandDetectorModule module{
        queue, &fake_now, &clock,
        imu_topic, position_topic, thrust_topic, range_topic, output_topic,
        config};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    auto publish = [&](const std::uint64_t timestamp_us,
                       const std::uint8_t quality) {
        clock.advance_us(timestamp_us - clock.now());
        (void)imu_topic.publish(make_imu(timestamp_us));
        (void)position_topic.publish(make_position(timestamp_us));
        (void)thrust_topic.publish(make_thrust(timestamp_us));
        (void)range_topic.publish(make_range(timestamp_us, true, quality));
        ASSERT_TRUE(queue.run_one(clock.now()));
    };

    publish(1000U, 10U);
    publish(1499U, 10U);
    VehicleLandDetected output{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(output_topic.copy(output, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(output.valid);
    EXPECT_FALSE(output.ground_contact);

    publish(1500U, 10U);
    ASSERT_EQ(output_topic.copy(output, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(output.ground_contact);
}

TEST(LandDetectorModule, PeriodicWakeExpiresStateWhenAllInputsStop)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(1000U);
    WorkQueue queue{queue_mutex};

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLocalPosition> position_topic{
        shahbaz::msg::TopicId::VehicleLocalPosition, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> thrust_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus,
        topic_data_mutex, topic_callback_mutex};
    Topic<DistanceSensor> range_topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> output_topic{
        shahbaz::msg::TopicId::VehicleLandDetected,
        topic_data_mutex, topic_callback_mutex};

    LandDetectorModuleConfig config{};
    config.update_interval_us = 50U;
    config.max_imu_age_us = 100U;
    config.max_position_age_us = 100U;
    config.max_thrust_age_us = 100U;
    config.max_range_age_us = 100U;
    config.max_core_source_skew_us = 100U;

    LandDetectorModule module{
        queue, &fake_now, &clock,
        imu_topic, position_topic, thrust_topic, range_topic, output_topic,
        config};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now())); // initial invalid snapshot

    (void)imu_topic.publish(make_imu(1000U));
    (void)position_topic.publish(make_position(1000U));
    (void)thrust_topic.publish(make_thrust(1000U));
    (void)range_topic.publish(make_range(1000U));
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.last_update_valid());

    clock.advance_us(150U); // No topic callback arrives; the periodic run must expire data.
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());

    VehicleLandDetected output{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(output_topic.copy(output, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(output.valid);
    EXPECT_FALSE(output.ground_contact);
    EXPECT_FALSE(output.maybe_landed);
    EXPECT_FALSE(output.landed);
}

TEST(LandDetectorModule, ReportsCallbackRegistrationFailure)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    WorkQueue queue{queue_mutex};

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLocalPosition> position_topic{
        shahbaz::msg::TopicId::VehicleLocalPosition, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> thrust_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus,
        topic_data_mutex, topic_callback_mutex};
    Topic<DistanceSensor> range_topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> output_topic{
        shahbaz::msg::TopicId::VehicleLandDetected,
        topic_data_mutex, topic_callback_mutex};

    std::array<shahbaz::middleware::uorb::CallbackHandle, 8U> handles{};
    for (auto& handle : handles) {
        ASSERT_EQ(imu_topic.subscribe(&noop_topic_callback, &handle, handle),
                  shahbaz::middleware::uorb::TopicStatus::Ok);
    }

    LandDetectorModule module{
        queue, &fake_now, &clock,
        imu_topic, position_topic, thrust_topic, range_topic, output_topic};
    EXPECT_FALSE(module.ready());
    EXPECT_EQ(module.start(), WorkQueueStatus::InvalidArgument);
}
