/**
 * @file ekf_module_test.cpp
 * @brief Aiding-source, estimator and reactive uORB/WorkQueue integration tests.
 */
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/ekf/BaroHeightAid.hpp"
#include "shahbaz/modules/ekf/EkfEstimator.hpp"
#include "shahbaz/modules/ekf/EkfModule.hpp"
#include "shahbaz/modules/ekf/RangefinderHeightAid.hpp"

namespace {

using shahbaz::msg::DistanceSensor;
using shahbaz::msg::SensorCombined;
using shahbaz::msg::VehicleAirData;
using shahbaz::msg::VehicleAttitude;
using shahbaz::msg::VehicleLandDetected;
using shahbaz::msg::VehicleLocalPosition;
using shahbaz::modules::ekf::BaroHeightAid;
using shahbaz::modules::ekf::BaroHeightAidConfig;
using shahbaz::modules::ekf::EkfEstimator;
using shahbaz::modules::ekf::EkfEstimatorConfig;
using shahbaz::modules::ekf::EkfModule;
using shahbaz::modules::ekf::HeightBiasConfig;
using shahbaz::modules::ekf::HeightBiasEstimator;
using shahbaz::modules::ekf::RangefinderHeightAid;
using shahbaz::modules::ekf::RangefinderHeightAidConfig;
using shahbaz::platform::hrt_abstime;
using shahbaz::test::FakeClock;
using shahbaz::test::HostMutex;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;

constexpr float kGravity = 9.80665F;
constexpr float kPi = 3.14159265358979323846F;
constexpr float radians(const float degrees) noexcept
{
    return degrees * kPi / 180.0F;
}

SensorCombined make_imu(const std::uint64_t timestamp_us)
{
    SensorCombined sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.gyro_rad[0] = 0.0F;
    sample.gyro_rad[1] = 0.0F;
    sample.gyro_rad[2] = 0.0F;
    sample.accel_m_s2[0] = 0.0F;
    sample.accel_m_s2[1] = 0.0F;
    sample.accel_m_s2[2] = -kGravity;
    sample.gyro_integral_dt_s = 0.004F;
    sample.accel_integral_dt_s = 0.004F;
    sample.valid_flags = 0x03U;
    sample.delta_angle_rad[0] = 0.0F;
    sample.delta_angle_rad[1] = 0.0F;
    sample.delta_angle_rad[2] = 0.0F;
    sample.delta_velocity_m_s[0] = 0.0F;
    sample.delta_velocity_m_s[1] = 0.0F;
    sample.delta_velocity_m_s[2] = -kGravity * 0.004F;
    sample.valid = true;
    return sample;
}

VehicleAirData make_baro(
    const std::uint64_t timestamp_us,
    const float altitude_up_m = 0.0F,
    const float temperature_c = 25.0F)
{
    VehicleAirData sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.baro_alt_rel_m = altitude_up_m;
    sample.pressure_pa = 101325.0F;
    sample.temperature_c = temperature_c;
    sample.valid = true;
    return sample;
}

DistanceSensor make_range(
    const std::uint64_t timestamp_us,
    const float distance_m = 0.5F,
    const std::uint8_t quality = 100U,
    const float maximum_m = 2.0F)
{
    DistanceSensor sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.min_distance_m = 0.05F;
    sample.max_distance_m = maximum_m;
    sample.current_distance_m = distance_m;
    sample.signal_quality = quality;
    sample.range_status = 0U;
    sample.valid = true;
    return sample;
}

VehicleAttitude make_attitude(const std::uint64_t timestamp_us)
{
    VehicleAttitude sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.q[0] = 1.0F;
    sample.q[1] = 0.0F;
    sample.q[2] = 0.0F;
    sample.q[3] = 0.0F;
    sample.valid = true;
    return sample;
}

VehicleLandDetected make_land(
    const std::uint64_t timestamp_us,
    const bool ground_contact = true)
{
    VehicleLandDetected sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.ground_contact = ground_contact;
    sample.landed = ground_contact;
    sample.valid = true;
    return sample;
}

hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

void noop_topic_callback(void*) noexcept {}

} // namespace

TEST(HeightBiasEstimator, LearnsOnlyWithGroundContactAndStationaryEvidence)
{
    HeightBiasConfig config{};
    config.learning_alpha = 0.5F;
    HeightBiasEstimator estimator{config};

    EXPECT_FALSE(estimator.update(0.0F, 1.0F, 25.0F, false, true));
    EXPECT_FALSE(estimator.update(0.0F, 1.0F, 25.0F, true, false));
    EXPECT_FLOAT_EQ(estimator.bias_m(), 0.0F);

    EXPECT_TRUE(estimator.update(0.0F, 1.0F, 25.0F, true, true));
    EXPECT_FLOAT_EQ(estimator.bias_m(), 0.5F);
}

TEST(HeightBiasEstimator, BoundsThermalSlopeAndRejectsInvalidConfiguration)
{
    HeightBiasConfig config{};
    config.learning_alpha = 1.0F;
    config.max_temperature_slope_m_per_c = 0.02F;
    HeightBiasEstimator estimator{config};
    ASSERT_TRUE(estimator.valid_config());

    EXPECT_TRUE(estimator.update(0.0F, 0.0F, 20.0F, true, true));
    EXPECT_TRUE(estimator.update(0.0F, 1.0F, 30.0F, true, true));
    EXPECT_NEAR(estimator.temperature_slope_m_per_c(), 0.02F, 1.0e-6F);

    config.max_abs_bias_m = -1.0F;
    HeightBiasEstimator invalid{config};
    EXPECT_FALSE(invalid.valid_config());
}

TEST(BaroHeightAid, LearnsOneTimePerUniqueSampleAndOnlyOnGround)
{
    BaroHeightAidConfig config{};
    config.bias.learning_alpha = 0.5F;
    BaroHeightAid aid{config};
    ASSERT_TRUE(aid.valid_config());

    const auto baro = make_baro(1000U, 0.0F);
    auto result = aid.evaluate(baro, 1001U, 1.0F, 0.1F,
                               shahbaz::msg::kInvalidFloat, false, true, true);
    ASSERT_TRUE(result.valid);
    EXPECT_NEAR(aid.bias_estimator().bias_m(), 0.5F, 1.0e-6F);

    // A second evaluation of the same topic snapshot may fuse, but cannot
    // train the adaptive bias twice.
    result = aid.evaluate(baro, 1001U, 1.0F, 0.1F,
                          shahbaz::msg::kInvalidFloat, false, true, true);
    ASSERT_TRUE(result.valid);
    EXPECT_NEAR(aid.bias_estimator().bias_m(), 0.5F, 1.0e-6F);

    BaroHeightAid no_ground_aid{config};
    result = no_ground_aid.evaluate(
        baro, 1001U, 1.0F, 0.1F,
        shahbaz::msg::kInvalidFloat, false, false, true);
    ASSERT_TRUE(result.valid);
    EXPECT_FLOAT_EQ(no_ground_aid.bias_estimator().bias_m(), 0.0F);
}

TEST(BaroHeightAid, AppliesGroundEffectDeadzoneAndInflatesVariance)
{
    BaroHeightAidConfig config{};
    BaroHeightAid aid{config};
    const auto sample = make_baro(2000U, 1.1F); // raw NED z = -1.1 m.
    const auto result = aid.evaluate(
        sample, 2001U, -1.0F, 0.02F, 0.3F, true, false, false);

    ASSERT_TRUE(result.valid);
    EXPECT_TRUE(result.ground_effect_deadzone);
    EXPECT_NEAR(result.z_down_m, -1.0F, 1.0e-6F);
    EXPECT_NEAR(result.variance_m2,
                config.measurement_variance_m2 *
                    config.ground_effect_variance_scale,
                1.0e-6F);
}

TEST(BaroHeightAid, RejectsInnovationOutlierStaleAndFutureSamples)
{
    BaroHeightAid aid{};
    auto sample = make_baro(3000U, 20.0F);
    auto result = aid.evaluate(
        sample, 3001U, 0.0F, 0.1F,
        shahbaz::msg::kInvalidFloat, false, false, false);
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(result.innovation_rejected);

    sample = make_baro(1000U, 0.0F);
    result = aid.evaluate(sample, 300000U, 0.0F, 0.1F,
                          shahbaz::msg::kInvalidFloat, false, false, false);
    EXPECT_FALSE(result.valid);

    sample = make_baro(4000U, 0.0F);
    result = aid.evaluate(sample, 3999U, 0.0F, 0.1F,
                          shahbaz::msg::kInvalidFloat, false, false, false);
    EXPECT_FALSE(result.valid);

    BaroHeightAidConfig invalid_config{};
    invalid_config.bias.max_temperature_slope_m_per_c = -0.1F;
    BaroHeightAid invalid{invalid_config};
    EXPECT_FALSE(invalid.valid_config());
}

TEST(RangefinderHeightAid, SeparatesHaglFromTakeoffRelativeNedZ)
{
    RangefinderHeightAid aid{};
    auto attitude = make_attitude(1000U);
    auto range = make_range(1000U, 0.5F);
    const auto first = aid.evaluate(range, attitude, 1000U, 0.0F);
    ASSERT_TRUE(first.hagl_valid);
    EXPECT_FALSE(first.z_valid);

    ASSERT_TRUE(aid.capture_ground_reference(first, make_land(1000U)));
    EXPECT_TRUE(aid.has_ground_reference());

    attitude.timestamp_sample = 2000U;
    range = make_range(2000U, 0.7F);
    const auto climbed = aid.evaluate(range, attitude, 2000U, 0.0F);
    ASSERT_TRUE(climbed.hagl_valid);
    ASSERT_TRUE(climbed.z_valid);
    EXPECT_NEAR(climbed.hagl_m, 0.7F, 1.0e-5F);
    EXPECT_NEAR(climbed.z_tof_rel_m, -0.2F, 1.0e-5F);
}

TEST(RangefinderHeightAid, CorrectsTiltAndSensorOffsetGeometry)
{
    RangefinderHeightAidConfig config{};
    config.minimum_beam_down_cosine = 0.8F;
    config.sensor_offset_body_frd = {0.0F, 0.0F, 0.1F};
    RangefinderHeightAid aid{config};

    VehicleAttitude attitude = make_attitude(1000U);
    const float half_roll = 0.5F * radians(30.0F);
    attitude.q[0] = std::cos(half_roll);
    attitude.q[1] = std::sin(half_roll);

    const auto result = aid.evaluate(make_range(1000U, 1.0F), attitude, 1000U, 0.0F);
    ASSERT_TRUE(result.hagl_valid);
    EXPECT_NEAR(result.vertical_beam_cosine, std::cos(radians(30.0F)), 1.0e-5F);
    EXPECT_NEAR(result.hagl_m, std::cos(radians(30.0F)) +
                                  0.1F * std::cos(radians(30.0F)),
                1.0e-5F);
}

TEST(RangefinderHeightAid, RejectsBadAttitudeQualityAndOutOfFieldOfView)
{
    RangefinderHeightAid aid{};
    auto attitude = make_attitude(1000U);
    auto range = make_range(1000U, 0.5F, 10U);
    EXPECT_FALSE(aid.evaluate(range, attitude, 1000U, 0.0F).hagl_valid);

    range = make_range(1000U, 0.5F);
    const float half_roll = 0.5F * radians(80.0F);
    attitude.q[0] = std::cos(half_roll);
    attitude.q[1] = std::sin(half_roll);
    EXPECT_FALSE(aid.evaluate(range, attitude, 1000U, 0.0F).hagl_valid);

    attitude = make_attitude(1000U);
    EXPECT_FALSE(aid.evaluate(range, attitude, 1000U + 200000U, 0.0F).hagl_valid);
}

TEST(RangefinderHeightAid, KinematicJumpInvalidatesHaglAndRelativeHeight)
{
    RangefinderHeightAidConfig config{};
    config.jump_base_gate_m = 0.1F;
    config.jump_rate_error_m_s = 0.0F;
    config.base_range_sigma_m = 0.001F;
    RangefinderHeightAid aid{config};

    auto attitude = make_attitude(1000U);
    auto first = aid.evaluate(make_range(1000U, 0.5F), attitude, 1000U, 0.0F);
    ASSERT_TRUE(first.hagl_valid);
    ASSERT_TRUE(aid.capture_ground_reference(first, make_land(1000U)));

    attitude.timestamp_sample = 5000U;
    const auto jump = aid.evaluate(
        make_range(5000U, 1.5F), attitude, 5000U, 0.0F);
    EXPECT_TRUE(jump.rejected_kinematic_jump);
    EXPECT_FALSE(jump.hagl_valid);
    EXPECT_FALSE(jump.z_valid);
}

TEST(RangefinderHeightAid, RangeWeightChangesContinuouslyAroundTwoMeters)
{
    RangefinderHeightAid aid{};
    auto attitude = make_attitude(1000U);
    const auto below = aid.evaluate(
        make_range(1000U, 1.99F, 100U, 3.0F), attitude, 1000U, 0.0F);
    attitude.timestamp_sample = 2000U;
    const auto at = aid.evaluate(
        make_range(2000U, 2.0F, 100U, 3.0F), attitude, 2000U, 0.0F);
    attitude.timestamp_sample = 3000U;
    const auto above = aid.evaluate(
        make_range(3000U, 2.01F, 100U, 3.0F), attitude, 3000U, 0.0F);

    ASSERT_TRUE(below.hagl_valid);
    ASSERT_TRUE(at.hagl_valid);
    ASSERT_TRUE(above.hagl_valid);
    EXPECT_LT(std::fabs(below.range_weight - at.range_weight), 0.01F);
    EXPECT_LT(std::fabs(at.range_weight - above.range_weight), 0.01F);
}

TEST(EkfEstimator, BarometerProvidesZWithoutClaimingHagl)
{
    EkfEstimator estimator{};
    auto imu = make_imu(10000U);
    const auto barometer = make_baro(10000U, 1.0F);
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};

    ASSERT_TRUE(estimator.process(
        imu, barometer, DistanceSensor{}, VehicleLandDetected{}, 10000U,
        attitude, position));
    EXPECT_TRUE(attitude.valid);
    EXPECT_NEAR(attitude.q[0], 1.0F, 1.0e-5F);
    EXPECT_TRUE(position.valid);
    EXPECT_TRUE(position.z_valid);
    EXPECT_FALSE(position.hagl_valid);
    EXPECT_LT(position.z_m, 0.0F);
    // Barometer observes z + offset; with equal initial priors the first
    // scalar update is deliberately shared between these two states.
    EXPECT_NEAR(position.z_m + estimator.core().state().baro_offset,
                -1.0F, 0.1F);
    EXPECT_TRUE(std::isfinite(position.z_uncertainty_m));
}

TEST(EkfEstimator, ToFWithoutTakeoffReferenceOnlyProvidesHagl)
{
    EkfEstimator estimator{};
    auto imu = make_imu(10000U);
    const auto range = make_range(10000U, 0.6F);
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};

    ASSERT_TRUE(estimator.process(
        imu, VehicleAirData{}, range, VehicleLandDetected{}, 10000U,
        attitude, position));
    EXPECT_TRUE(attitude.valid);
    EXPECT_TRUE(position.valid);
    EXPECT_FALSE(position.z_valid);
    EXPECT_TRUE(position.hagl_valid);
    EXPECT_NEAR(position.hagl_m, 0.6F, 1.0e-5F);
}

TEST(EkfEstimator, FreshToFCanAidZAfterExplicitGroundReferenceWhenBaroIsInvalid)
{
    EkfEstimator estimator{};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};

    auto imu = make_imu(10000U);
    const auto range_at_ground = make_range(10000U, 0.5F);
    ASSERT_TRUE(estimator.process(
        imu, VehicleAirData{}, range_at_ground, make_land(10000U),
        10000U, attitude, position));
    EXPECT_FALSE(position.z_valid);
    ASSERT_TRUE(position.hagl_valid);

    imu = make_imu(14000U);
    const auto range_after_climb = make_range(14000U, 0.7F);
    ASSERT_TRUE(estimator.process(
        imu, VehicleAirData{}, range_after_climb, make_land(14000U, false),
        14000U, attitude, position));
    EXPECT_TRUE(position.z_valid);
    EXPECT_TRUE(position.hagl_valid);
    EXPECT_LT(position.z_m, 0.0F);
    EXPECT_NEAR(position.z_m, -0.2F, 0.12F);
}

TEST(EkfEstimator, SensorTimeoutClearsValidityInsteadOfHoldingStaleMeasurements)
{
    EkfEstimator estimator{};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};

    auto imu = make_imu(10000U);
    ASSERT_TRUE(estimator.process(
        imu, make_baro(10000U, 0.5F), make_range(10000U, 0.5F),
        make_land(10000U), 10000U, attitude, position));
    EXPECT_TRUE(position.z_valid);
    EXPECT_TRUE(position.hagl_valid);

    // Explicit invalid messages model a driver reporting an outage.
    imu = make_imu(14000U);
    ASSERT_TRUE(estimator.process(
        imu, VehicleAirData{}, make_range(14000U, 2.1F, 100U, 2.0F),
        VehicleLandDetected{}, 14000U, attitude, position));
    EXPECT_FALSE(position.z_valid);
    EXPECT_FALSE(position.hagl_valid);
    EXPECT_FALSE(position.valid);
    EXPECT_FALSE(std::isfinite(position.z_m));
    EXPECT_FALSE(std::isfinite(position.hagl_m));
}

TEST(EkfEstimator, RejectsCrossSourceDisagreementButKeepsIndependentHagl)
{
    EkfEstimatorConfig config{};
    config.rangefinder.jump_base_gate_m = 2.0F;
    config.rangefinder.jump_rate_error_m_s = 0.0F;
    config.minimum_range_baro_gate_m = 0.5F;
    config.range_baro_sigma_gate = 1.0F;
    EkfEstimator estimator{config};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};

    auto imu = make_imu(10000U);
    ASSERT_TRUE(estimator.process(
        imu, make_baro(10000U, 0.0F), make_range(10000U, 0.5F),
        make_land(10000U), 10000U, attitude, position));

    imu = make_imu(14000U);
    ASSERT_TRUE(estimator.process(
        imu, make_baro(14000U, 0.0F), make_range(14000U, 1.5F),
        make_land(14000U, false), 14000U, attitude, position));
    EXPECT_TRUE(position.z_valid); // Barometer remains the accepted source.
    EXPECT_TRUE(position.hagl_valid); // HAGL is independent of z aiding.
    EXPECT_NEAR(position.hagl_m, 1.5F, 1.0e-5F);
    EXPECT_NEAR(position.z_m, 0.0F, 0.15F);
}

TEST(EkfEstimator, RejectsDuplicateAndOutOfOrderImuEpochs)
{
    EkfEstimator estimator{};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};
    const auto imu = make_imu(10000U);
    ASSERT_TRUE(estimator.process(
        imu, make_baro(10000U), DistanceSensor{}, VehicleLandDetected{},
        10000U, attitude, position));
    EXPECT_FALSE(estimator.process(
        imu, make_baro(10000U), DistanceSensor{}, VehicleLandDetected{},
        10000U, attitude, position));

    auto older = make_imu(9000U);
    EXPECT_FALSE(estimator.process(
        older, VehicleAirData{}, DistanceSensor{}, VehicleLandDetected{},
        10000U, attitude, position));
    EXPECT_FALSE(attitude.valid);
    EXPECT_FALSE(position.valid);
}

TEST(EkfEstimator, DelayedTofUsesAttitudeAtOrBeforeItsSampleTime)
{
    EkfEstimator estimator{};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};

    auto imu = make_imu(10000U);
    ASSERT_TRUE(estimator.process(
        imu, VehicleAirData{}, DistanceSensor{}, VehicleLandDetected{},
        10000U, attitude, position));

    imu = make_imu(14000U);
    // The ToF sample is delayed by 2 ms. The estimator must use its buffered
    // attitude at/before t=12000 us, not a future attitude.
    const auto delayed_range = make_range(12000U, 0.6F);
    ASSERT_TRUE(estimator.process(
        imu, VehicleAirData{}, delayed_range, VehicleLandDetected{},
        14000U, attitude, position));
    EXPECT_TRUE(position.hagl_valid);
    EXPECT_NEAR(position.hagl_m, 0.6F, 1.0e-5F);
}

TEST(EkfEstimator, FollowsAscentAndDescentTruthWithIndependentHagl)
{
    EkfEstimator estimator{};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};
    std::uint64_t timestamp = 50000U;

    ASSERT_TRUE(estimator.process(
        make_imu(timestamp), make_baro(timestamp, 0.0F),
        make_range(timestamp, 0.5F), make_land(timestamp),
        timestamp, attitude, position));
    ASSERT_TRUE(position.z_valid);
    ASSERT_TRUE(position.hagl_valid);

    float z_squared_error = 0.0F;
    float hagl_squared_error = 0.0F;
    std::size_t sample_count = 0U;
    for (std::uint32_t step = 1U; step <= 200U; ++step) {
        const float altitude_up_m = step <= 100U
            ? static_cast<float>(step) * 0.002F
            : static_cast<float>(200U - step) * 0.002F;
        timestamp += 4000U;
        ASSERT_TRUE(estimator.process(
            make_imu(timestamp),
            make_baro(timestamp, altitude_up_m),
            make_range(timestamp, 0.5F + altitude_up_m),
            make_land(timestamp, false),
            timestamp,
            attitude,
            position));
        ASSERT_TRUE(position.z_valid);
        ASSERT_TRUE(position.hagl_valid);
        const float z_error = position.z_m + altitude_up_m;
        const float hagl_error = position.hagl_m - (0.5F + altitude_up_m);
        z_squared_error += z_error * z_error;
        hagl_squared_error += hagl_error * hagl_error;
        ++sample_count;
    }

    ASSERT_GT(sample_count, 0U);
    const float z_rms = std::sqrt(z_squared_error / static_cast<float>(sample_count));
    const float hagl_rms =
        std::sqrt(hagl_squared_error / static_cast<float>(sample_count));
    RecordProperty("z_rms_m", std::to_string(z_rms));
    RecordProperty("hagl_rms_m", std::to_string(hagl_rms));
    EXPECT_LT(z_rms, 0.03F);
    EXPECT_LT(hagl_rms, 0.01F);
    EXPECT_GT(position.z_uncertainty_m, 0.0F);
    EXPECT_GT(position.hagl_uncertainty_m, 0.0F);
}

TEST(EkfEstimator, FreshBarometerContinuesWhenTofTimesOut)
{
    EkfEstimator estimator{};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};

    const auto first_range = make_range(10000U, 0.6F);
    ASSERT_TRUE(estimator.process(
        make_imu(10000U), make_baro(10000U, 0.1F),
        first_range, make_land(10000U),
        10000U, attitude, position));
    ASSERT_TRUE(position.z_valid);
    ASSERT_TRUE(position.hagl_valid);
    const float previous_z = position.z_m;

    // Keep the last ToF topic snapshot unchanged while fresh barometer and
    // IMU samples continue. HAGL must become invalid at the sensor timeout.
    for (std::uint64_t timestamp = 14000U; timestamp <= 162000U;
         timestamp += 4000U) {
        ASSERT_TRUE(estimator.process(
            make_imu(timestamp), make_baro(timestamp, 0.1F),
            first_range, make_land(timestamp, false),
            timestamp, attitude, position));
    }
    EXPECT_TRUE(position.z_valid);
    EXPECT_FALSE(position.hagl_valid);
    EXPECT_TRUE(position.valid);
    EXPECT_LT(std::fabs(position.z_m - previous_z), 0.15F);
}
TEST(EkfEstimator, DoesNotInventHeightWhenBothSourcesAreUnavailable)
{
    EkfEstimator estimator{};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};

    auto invalid_range = make_range(10000U, 2.1F, 100U, 2.0F);
    ASSERT_TRUE(estimator.process(
        make_imu(10000U), VehicleAirData{}, invalid_range,
        VehicleLandDetected{}, 10000U, attitude, position));
    EXPECT_TRUE(attitude.valid);
    EXPECT_FALSE(position.z_valid);
    EXPECT_FALSE(position.hagl_valid);
    EXPECT_FALSE(position.valid);
}

TEST(EkfModule, SchedulesOnInputsAndPublishesFreshAndInvalidSnapshots)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(10000U);
    WorkQueue estimator_queue{queue_mutex};

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAirData> barometer_topic{
        shahbaz::msg::TopicId::VehicleAirData, topic_data_mutex, topic_callback_mutex};
    Topic<DistanceSensor> range_topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> land_topic{
        shahbaz::msg::TopicId::VehicleLandDetected, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAttitude> attitude_topic{
        shahbaz::msg::TopicId::VehicleAttitude, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLocalPosition> local_position_topic{
        shahbaz::msg::TopicId::VehicleLocalPosition, topic_data_mutex, topic_callback_mutex};

    EkfModule module{
        estimator_queue, &fake_now, &clock,
        imu_topic, barometer_topic, range_topic, land_topic,
        attitude_topic, local_position_topic};
    ASSERT_TRUE(module.ready());

    EXPECT_EQ(barometer_topic.publish(make_baro(10000U, 0.4F)), 1U);
    EXPECT_EQ(range_topic.publish(make_range(10000U, 0.5F)), 1U);
    EXPECT_EQ(land_topic.publish(make_land(10000U)), 1U);
    EXPECT_EQ(imu_topic.publish(make_imu(10000U)), 1U);
    EXPECT_EQ(estimator_queue.size(), 1U);
    ASSERT_TRUE(estimator_queue.run_one(clock.now()));
    EXPECT_TRUE(module.last_update_valid());

    VehicleAttitude attitude{};
    VehicleLocalPosition position{};
    std::uint64_t attitude_generation = 0U;
    std::uint64_t position_generation = 0U;
    ASSERT_EQ(attitude_topic.copy(attitude, attitude_generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    ASSERT_EQ(local_position_topic.copy(position, position_generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_TRUE(attitude.valid);
    EXPECT_TRUE(position.z_valid);
    EXPECT_TRUE(position.hagl_valid);

    // A subsequent invalid IMU sample still publishes invalid output snapshots.
    clock.advance_us(4000U);
    auto bad_imu = make_imu(clock.now());
    bad_imu.valid_flags = 0U;
    (void)imu_topic.publish(bad_imu);
    ASSERT_TRUE(estimator_queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());
    ASSERT_EQ(attitude_topic.copy(attitude, attitude_generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    ASSERT_EQ(local_position_topic.copy(position, position_generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(attitude.valid);
    EXPECT_FALSE(position.valid);
    EXPECT_FALSE(position.z_valid);
    EXPECT_FALSE(position.hagl_valid);
}

TEST(EkfModule, ReportsCallbackRegistrationFailure)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    WorkQueue queue{queue_mutex};

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAirData> barometer_topic{
        shahbaz::msg::TopicId::VehicleAirData, topic_data_mutex, topic_callback_mutex};
    Topic<DistanceSensor> range_topic{
        shahbaz::msg::TopicId::DistanceSensor, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> land_topic{
        shahbaz::msg::TopicId::VehicleLandDetected, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleAttitude> attitude_topic{
        shahbaz::msg::TopicId::VehicleAttitude, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLocalPosition> local_position_topic{
        shahbaz::msg::TopicId::VehicleLocalPosition, topic_data_mutex, topic_callback_mutex};

    // Occupy all callbacks on a topic to verify ready() fails closed.
    std::array<shahbaz::middleware::uorb::CallbackHandle, 8U> handles{};
    for (auto& handle : handles) {
        ASSERT_EQ(imu_topic.subscribe(&noop_topic_callback, &handle, handle),
                  shahbaz::middleware::uorb::TopicStatus::Ok);
    }

    EkfModule module{
        queue, &fake_now, &clock,
        imu_topic, barometer_topic, range_topic, land_topic,
        attitude_topic, local_position_topic};
    EXPECT_FALSE(module.ready());
    EXPECT_EQ(module.start(), WorkQueueStatus::InvalidArgument);
}

TEST(EkfEstimator, InvalidImuDoesNotMutateEstimatorState)
{
    EkfEstimator estimator{};
    VehicleAttitude attitude{};
    VehicleLocalPosition position{};
    auto imu = make_imu(10000U);
    ASSERT_TRUE(estimator.process(
        imu, make_baro(10000U, 0.3F), DistanceSensor{}, VehicleLandDetected(),
        10000U, attitude, position));
    const float z_before = estimator.core().state().z_down;

    imu = make_imu(14000U);
    imu.accel_m_s2[2] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(estimator.process(
        imu, VehicleAirData{}, DistanceSensor{}, VehicleLandDetected(),
        14000U, attitude, position));
    EXPECT_FLOAT_EQ(estimator.core().state().z_down, z_before);
    EXPECT_FALSE(attitude.valid);
    EXPECT_FALSE(position.valid);
}
