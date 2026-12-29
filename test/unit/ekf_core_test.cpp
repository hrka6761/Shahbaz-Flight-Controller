/**
 * @file ekf_core_test.cpp
 * @brief Truth-profile, covariance and delayed-IMU tests for the ten-state EKF.
 */

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "shahbaz/modules/ekf/EkfCore.hpp"

namespace {

using shahbaz::math::Vector3f;
using shahbaz::modules::ekf::DelayedMeasurementBuffer;
using shahbaz::modules::ekf::EkfCore;
using shahbaz::modules::ekf::ImuDelta;
using shahbaz::modules::ekf::ImuDownSampler;
using shahbaz::modules::ekf::ImuSample;
using shahbaz::modules::ekf::TimedMeasurement;

constexpr float kPi = 3.14159265358979323846F;
constexpr float to_rad(const float degrees) noexcept { return degrees * kPi / 180.0F; }
constexpr float to_deg(const float radians) noexcept { return radians * 180.0F / kPi; }

std::array<float, 4U> quaternion_from_euler(
    const float roll,
    const float pitch,
    const float yaw = 0.0F) noexcept
{
    const float cr = std::cos(0.5F * roll);
    const float sr = std::sin(0.5F * roll);
    const float cp = std::cos(0.5F * pitch);
    const float sp = std::sin(0.5F * pitch);
    const float cy = std::cos(0.5F * yaw);
    const float sy = std::sin(0.5F * yaw);
    return {
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    };
}

Vector3f rotate_ned_to_body(
    const std::array<float, 4U>& q,
    const Vector3f& value) noexcept
{
    const std::array<float, 4U> conjugate{q[0U], -q[1U], -q[2U], -q[3U]};
    const Vector3f vector{conjugate[1U], conjugate[2U], conjugate[3U]};
    const Vector3f twice_cross = 2.0F * vector.cross(value);
    return value + conjugate[0U] * twice_cross + vector.cross(twice_cross);
}

Vector3f gravity_specific_force(const float roll, const float pitch) noexcept
{
    const auto q = quaternion_from_euler(roll, pitch);
    return rotate_ned_to_body(q, {0.0F, 0.0F, -EkfCore::kGravityMps2});
}

} // namespace

TEST(EkfCore, DeclaresTenErrorComponentsAndFullCovariance)
{
    static_assert(EkfCore::kErrorStateSize == 10U);
    EkfCore ekf;
    EXPECT_GT(ekf.covariance_at(0U, 0U), 0.0F);
    EXPECT_FLOAT_EQ(ekf.covariance_at(0U, 1U), 0.0F);
    EXPECT_TRUE(ekf.covariance_is_finite_positive());
}

TEST(EkfCore, PropagatesNormalizedAttitudeAndKeepsFullCovariancePositiveFor100000Steps)
{
    EkfCore ekf;
    for (std::uint32_t i = 0U; i < 100000U; ++i) {
        ASSERT_TRUE(ekf.predict(
            {0.0F, 0.0F, 0.0F},
            {0.0F, 0.0F, -EkfCore::kGravityMps2},
            0.004F));
    }

    const auto& state = ekf.state();
    EXPECT_NEAR(state.q[0U], 1.0F, 1.0e-5F);
    EXPECT_NEAR(state.z_down, 0.0F, 0.01F);
    EXPECT_NEAR(state.vz_down, 0.0F, 0.01F);
    EXPECT_TRUE(ekf.covariance_is_finite_positive());
    for (const float p : ekf.covariance()) {
        EXPECT_TRUE(std::isfinite(p));
        EXPECT_GT(p, 0.0F);
    }
    const auto& matrix = ekf.covariance_matrix();
    for (std::size_t row = 0U; row < EkfCore::kErrorStateSize; ++row) {
        for (std::size_t column = 0U; column < EkfCore::kErrorStateSize; ++column) {
            EXPECT_NEAR(
                matrix[row * EkfCore::kErrorStateSize + column],
                matrix[column * EkfCore::kErrorStateSize + row],
                1.0e-4F);
        }
    }
}

TEST(EkfCore, RejectsNanInfAndInvalidDtWithoutMutatingStateOrCovariance)
{
    EkfCore ekf;
    ASSERT_TRUE(ekf.predict(
        {0.01F, 0.0F, 0.0F}, {0.0F, 0.0F, -9.8F}, 0.004F));
    const auto before_state = ekf.state();
    const auto before_covariance = ekf.covariance_matrix();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    EXPECT_FALSE(ekf.predict({nan, 0.0F, 0.0F}, {0.0F, 0.0F, -9.8F}, 0.004F));
    EXPECT_FALSE(ekf.predict({0.0F, 0.0F, 0.0F}, {0.0F, inf, -9.8F}, 0.004F));
    EXPECT_FALSE(ekf.predict({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, -9.8F}, 0.0F));

    EXPECT_FLOAT_EQ(ekf.state().q[0U], before_state.q[0U]);
    EXPECT_FLOAT_EQ(ekf.state().z_down, before_state.z_down);
    EXPECT_EQ(ekf.covariance_matrix(), before_covariance);
    EXPECT_TRUE(ekf.covariance_is_finite_positive());
}

TEST(EkfCore, GravityAidingConvergesRollAndPitchToLessThanOneDegreeRms)
{
    struct TruthProfile final { float roll; float pitch; };
    constexpr TruthProfile profiles[]{
        {to_rad(6.0F), to_rad(-5.0F)},
        {to_rad(-7.0F), to_rad(6.0F)},
        {to_rad(4.0F), to_rad(7.0F)}
    };

    float squared_error_sum = 0.0F;
    std::size_t error_count = 0U;
    for (const auto& truth : profiles) {
        EkfCore ekf;
        constexpr Vector3f gyro_bias{0.003F, -0.002F, 0.001F}; // rad/s
        for (std::uint32_t sample = 0U; sample < 200U; ++sample) {
            // 250 Hz, 0.8 s static profile; deterministic component noise <= 0.006 g.
            const float noise =
                ((sample % 2U == 0U) ? 0.006F : -0.006F) * EkfCore::kGravityMps2;
            Vector3f measured = gravity_specific_force(truth.roll, truth.pitch);
            measured.x += noise;
            measured.y -= noise * 0.5F;
            ASSERT_TRUE(ekf.predict(gyro_bias, measured, 0.004F));
            ASSERT_TRUE(ekf.update_gravity(measured));
        }

        const auto estimate = ekf.attitude();
        const float roll_error = to_deg(estimate.roll_rad - truth.roll);
        const float pitch_error = to_deg(estimate.pitch_rad - truth.pitch);
        squared_error_sum += roll_error * roll_error + pitch_error * pitch_error;
        error_count += 2U;
        EXPECT_LT(std::fabs(roll_error), 1.0F);
        EXPECT_LT(std::fabs(pitch_error), 1.0F);
    }

    const float rms_error = std::sqrt(
        squared_error_sum / static_cast<float>(error_count));
    EXPECT_LT(rms_error, 1.0F);
}

TEST(EkfCore, GravityGateRejectsSustainedLateralAcceleration)
{
    EkfCore ekf;
    const auto attitude_before = ekf.attitude();
    const Vector3f lateral_acceleration{
        0.30F * EkfCore::kGravityMps2, 0.0F, -EkfCore::kGravityMps2};

    for (std::uint32_t sample = 0U; sample < 1000U; ++sample) {
        EXPECT_FALSE(ekf.update_gravity(lateral_acceleration));
    }
    const auto attitude_after = ekf.attitude();
    EXPECT_NEAR(attitude_after.roll_rad, attitude_before.roll_rad, 1.0e-6F);
    EXPECT_NEAR(attitude_after.pitch_rad, attitude_before.pitch_rad, 1.0e-6F);
}

TEST(EkfCore, GravityAidingDoesNotClaimOrCorrectAbsoluteYaw)
{
    EkfCore ekf;
    constexpr float yaw_rate = 0.01F;
    for (std::uint32_t sample = 0U; sample < 250U; ++sample) {
        ASSERT_TRUE(ekf.predict(
            {0.0F, 0.0F, yaw_rate},
            {0.0F, 0.0F, -EkfCore::kGravityMps2},
            0.004F));
        ASSERT_TRUE(ekf.update_gravity(
            {0.0F, 0.0F, -EkfCore::kGravityMps2}));
    }
    const auto angles = ekf.attitude();
    EXPECT_NEAR(angles.yaw_rad, yaw_rate * 1.0F, 0.002F);
    EXPECT_NEAR(angles.roll_rad, 0.0F, 1.0e-3F);
    EXPECT_NEAR(angles.pitch_rad, 0.0F, 1.0e-3F);
}

TEST(EkfCore, ZeroGyroUpdateEstimatesBiasOnlyWhenCallerConfirmsStationary)
{
    EkfCore ekf;
    const Vector3f measured_bias{0.02F, -0.01F, 0.005F};
    EXPECT_FALSE(ekf.zero_gyro_update(measured_bias, 0.001F, false));

    for (std::uint32_t sample = 0U; sample < 300U; ++sample) {
        ASSERT_TRUE(ekf.zero_gyro_update(measured_bias, 0.001F, true));
    }
    EXPECT_NEAR(ekf.state().gyro_bias[0U], measured_bias.x, 0.002F);
    EXPECT_NEAR(ekf.state().gyro_bias[1U], measured_bias.y, 0.002F);
    EXPECT_NEAR(ekf.state().gyro_bias[2U], measured_bias.z, 0.002F);
    EXPECT_FALSE(ekf.zero_gyro_update({1.0F, 0.0F, 0.0F}, 0.001F, true));
}

TEST(EkfCore, BarometerUpdatesConvergePositionAndVerticalVelocity)
{
    EkfCore ekf;
    constexpr float dt = 0.004F;
    constexpr float descent_speed = 0.35F;
    for (std::uint32_t step = 0U; step < 1000U; ++step) {
        ASSERT_TRUE(ekf.predict(
            {0.0F, 0.0F, 0.0F},
            {0.0F, 0.0F, -EkfCore::kGravityMps2},
            dt));
        const float truth_z = descent_speed * static_cast<float>(step + 1U) * dt;
        ASSERT_TRUE(ekf.update_baro(truth_z, 0.01F));
    }
    EXPECT_NEAR(ekf.state().z_down, descent_speed * 4.0F, 0.10F);
    EXPECT_NEAR(ekf.state().vz_down, descent_speed, 0.12F);
}

TEST(EkfCore, ScalarJosephUpdatesPreserveCovarianceSymmetryAndPositiveDiagonal)
{
    EkfCore ekf;
    for (std::uint32_t sample = 0U; sample < 1000U; ++sample) {
        ASSERT_TRUE(ekf.predict(
            {0.0F, 0.0F, 0.001F},
            {0.0F, 0.0F, -EkfCore::kGravityMps2},
            0.004F));
        ASSERT_TRUE(ekf.update_baro(0.1F, 0.1F));
        ASSERT_TRUE(ekf.zero_gyro_update({0.001F, 0.0F, 0.001F}, 0.01F, true));
        EXPECT_TRUE(ekf.covariance_is_finite_positive());
    }
}

TEST(ImuDownSampler, IntegratesOneKilohertzInputsIntoFourMillisecondDeltas)
{
    ImuDownSampler downsampler{4000U, 10000U};
    ImuDelta delta{};
    for (std::uint64_t timestamp = 1000U; timestamp <= 5000U; timestamp += 1000U) {
        ImuSample sample{};
        sample.timestamp_sample_us = timestamp;
        sample.gyro_rad_s = {0.0F, 0.0F, 1.0F};
        sample.specific_force_m_s2 = {0.0F, 0.0F, -9.8F};
        const bool ready = downsampler.push(sample, delta);
        EXPECT_EQ(ready, timestamp == 5000U);
    }
    ASSERT_TRUE(delta.valid);
    EXPECT_EQ(delta.timestamp_start_us, 1000U);
    EXPECT_EQ(delta.timestamp_end_us, 5000U);
    EXPECT_NEAR(delta.dt_s, 0.004F, 1.0e-7F);
    EXPECT_NEAR(delta.delta_angle_rad.z, 0.004F, 1.0e-7F);
    EXPECT_NEAR(delta.delta_velocity_m_s.z, -0.0392F, 1.0e-5F);

    EkfCore ekf;
    EXPECT_TRUE(ekf.predict(delta));
}

TEST(ImuDownSampler, ResetsOnInvalidAndNonmonotonicSamples)
{
    ImuDownSampler downsampler{4000U, 10000U};
    ImuDelta delta{};
    ImuSample sample{};
    sample.timestamp_sample_us = 1000U;
    sample.gyro_rad_s = {};
    sample.specific_force_m_s2 = {0.0F, 0.0F, -9.8F};
    EXPECT_FALSE(downsampler.push(sample, delta));
    sample.timestamp_sample_us = 2000U;
    EXPECT_FALSE(downsampler.push(sample, delta));
    sample.timestamp_sample_us = 1500U;
    EXPECT_FALSE(downsampler.push(sample, delta));

    sample.timestamp_sample_us = 3000U;
    sample.gyro_rad_s.x = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(downsampler.push(sample, delta));
}

TEST(DelayedMeasurementBuffer, SelectsLatestMeasurementNotNewerThanImuTime)
{
    DelayedMeasurementBuffer<float, 4U> buffer;
    EXPECT_TRUE(buffer.push(1000U, 1.0F));
    EXPECT_TRUE(buffer.push(2000U, 2.0F));
    EXPECT_TRUE(buffer.push(3000U, 3.0F));

    TimedMeasurement<float> output{};
    EXPECT_FALSE(buffer.latest_at_or_before(999U, output));
    ASSERT_TRUE(buffer.latest_at_or_before(2500U, output));
    EXPECT_EQ(output.timestamp_sample_us, 2000U);
    EXPECT_FLOAT_EQ(output.value, 2.0F);
    ASSERT_TRUE(buffer.latest_at_or_before(3000U, output));
    EXPECT_FLOAT_EQ(output.value, 3.0F);
    EXPECT_FALSE(buffer.push(2500U, 2.5F));
}

TEST(DelayedMeasurementBuffer, OverwritesOldestOnCapacityAndCanClear)
{
    DelayedMeasurementBuffer<std::uint32_t, 2U> buffer;
    EXPECT_TRUE(buffer.push(1U, 10U));
    EXPECT_TRUE(buffer.push(2U, 20U));
    EXPECT_TRUE(buffer.push(3U, 30U));
    EXPECT_EQ(buffer.size(), 2U);
    TimedMeasurement<std::uint32_t> output{};
    EXPECT_FALSE(buffer.latest_at_or_before(1U, output));
    ASSERT_TRUE(buffer.latest_at_or_before(2U, output));
    EXPECT_EQ(output.value, 20U);
    buffer.clear();
    EXPECT_TRUE(buffer.empty());
}
