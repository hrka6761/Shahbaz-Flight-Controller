/**
 * @file mathlib_test.cpp
 * @brief Numerical, boundary and filter tests for the flight math library.
 */

#include <cmath>
#include <algorithm>
#include <limits>

#include <gtest/gtest.h>

#include "shahbaz/math/AlphaFilter.hpp"
#include "shahbaz/math/BiquadFilter.hpp"
#include "shahbaz/math/Integrator.hpp"
#include "shahbaz/math/Matrix.hpp"
#include "shahbaz/math/Quaternion.hpp"
#include "shahbaz/math/SlewRate.hpp"
#include "shahbaz/math/Vector.hpp"
#include "shahbaz/math/math.hpp"

using shahbaz::math::Dcmf;
using shahbaz::math::Matrix3f;
using shahbaz::math::Quatf;
using shahbaz::math::Vector3f;

TEST(VectorMath, CrossProductAndNormAreCorrect)
{
    const Vector3f x_axis{1.0F, 0.0F, 0.0F};
    const Vector3f y_axis{0.0F, 1.0F, 0.0F};
    const Vector3f z_axis = x_axis.cross(y_axis);
    EXPECT_FLOAT_EQ(z_axis.x, 0.0F);
    EXPECT_FLOAT_EQ(z_axis.y, 0.0F);
    EXPECT_FLOAT_EQ(z_axis.z, 1.0F);
    EXPECT_FLOAT_EQ(z_axis.norm(), 1.0F);
}

TEST(MatrixMath, IdentityAndProductPreserveVector)
{
    const Matrix3f identity = Matrix3f::identity();
    const Vector3f input{0.2F, -0.5F, 0.7F};
    const Vector3f output = identity * input;
    EXPECT_FLOAT_EQ(output.x, input.x);
    EXPECT_FLOAT_EQ(output.y, input.y);
    EXPECT_FLOAT_EQ(output.z, input.z);
}

TEST(QuaternionMath, ProductRotatesUnitZByNinetyDegreesAroundX)
{
    const Quatf q = Quatf::from_euler(1.57079632679F, 0.0F, 0.0F);
    const Vector3f output = q.rotate(Vector3f{0.0F, 0.0F, 1.0F});
    EXPECT_NEAR(output.x, 0.0F, 1.0e-5F);
    EXPECT_NEAR(output.y, -1.0F, 1.0e-5F);
    EXPECT_NEAR(output.z, 0.0F, 1.0e-5F);
}

TEST(QuaternionMath, EulerQuaternionDcmRoundTripIsAccurate)
{
    const Vector3f euler{0.7F, -0.4F, 2.2F};
    const Quatf quaternion = Quatf::from_euler(euler.x, euler.y, euler.z);
    const Dcmf dcm = Dcmf::from_quaternion(quaternion);
    const Quatf round_trip = Quatf::from_dcm(dcm);
    const Dcmf reconstructed = Dcmf::from_quaternion(round_trip);
    for (std::size_t row = 0U; row < 3U; ++row) {
        for (std::size_t col = 0U; col < 3U; ++col) {
            EXPECT_NEAR(reconstructed(row, col), dcm(row, col), 1.0e-5F);
        }
    }
    const Vector3f restored = quaternion.to_euler();
    EXPECT_NEAR(restored.x, euler.x, 1.0e-5F);
    EXPECT_NEAR(restored.y, euler.y, 1.0e-5F);
    EXPECT_NEAR(shahbaz::math::wrap_pi(restored.z - euler.z), 0.0F, 1.0e-5F);
}

TEST(QuaternionMath, DcmRoundTripStaysWithinToleranceAcrossEulerRange)
{
    for (int roll_step = -6; roll_step <= 6; ++roll_step) {
        const float roll = static_cast<float>(roll_step) * (shahbaz::math::kPi / 6.0F);
        for (int pitch_step = -3; pitch_step <= 3; ++pitch_step) {
            const float pitch = static_cast<float>(pitch_step) * (shahbaz::math::kPi / 6.0F);
            for (int yaw_step = -6; yaw_step <= 6; ++yaw_step) {
                const float yaw = static_cast<float>(yaw_step) * (shahbaz::math::kPi / 6.0F);
                const Dcmf original = Dcmf::from_quaternion(Quatf::from_euler(roll, pitch, yaw));
                const Dcmf restored = Dcmf::from_quaternion(Quatf::from_dcm(original));
                for (std::size_t row = 0U; row < 3U; ++row) {
                    for (std::size_t col = 0U; col < 3U; ++col) {
                        EXPECT_NEAR(restored(row, col), original(row, col), 1.0e-5F);
                    }
                }
            }
        }
    }
}

TEST(QuaternionMath, ZeroQuaternionNormalizesSafelyToIdentity)
{
    Quatf quaternion{0.0F, 0.0F, 0.0F, 0.0F};
    EXPECT_FALSE(quaternion.normalize());
    EXPECT_FLOAT_EQ(quaternion.w, 1.0F);
    EXPECT_FLOAT_EQ(quaternion.x, 0.0F);
}

TEST(QuaternionMath, GimbalLockProducesFiniteEulerAnglesAtBothSigns)
{
    const float half_pi = 0.5F * shahbaz::math::kPi;
    const Quatf positive = Quatf::from_euler(0.3F, half_pi, -0.8F);
    const Quatf negative = Quatf::from_euler(0.3F, -half_pi, -0.8F);
    const Vector3f positive_euler = positive.to_euler();
    const Vector3f negative_euler = negative.to_euler();

    EXPECT_TRUE(positive_euler.is_finite());
    EXPECT_TRUE(negative_euler.is_finite());
    EXPECT_NEAR(positive_euler.y, half_pi, 1.0e-5F);
    EXPECT_NEAR(negative_euler.y, -half_pi, 1.0e-5F);
}

TEST(QuaternionMath, EulerPitchRemainsAccurateNearPositiveAndNegativeGimbalLock)
{
    constexpr float offsets[] = {1.0e-2F, 1.0e-3F, 1.0e-4F, 1.0e-5F};
    const float half_pi = 0.5F * shahbaz::math::kPi;

    for (const float offset : offsets) {
        const float near_positive_gimbal = half_pi - offset;
        const float near_negative_gimbal = -half_pi + offset;

        const Quatf positive = Quatf::from_euler(0.3F, near_positive_gimbal, -0.8F);
        const Quatf negative = Quatf::from_euler(0.3F, near_negative_gimbal, -0.8F);
        const Vector3f positive_euler = positive.to_euler();
        const Vector3f negative_euler = negative.to_euler();

        EXPECT_TRUE(positive_euler.is_finite());
        EXPECT_TRUE(negative_euler.is_finite());
        EXPECT_NEAR(positive_euler.y, near_positive_gimbal, 1.0e-5F) << "offset=" << offset;
        EXPECT_NEAR(negative_euler.y, near_negative_gimbal, 1.0e-5F) << "offset=" << offset;
    }
}

TEST(ScalarMath, WrapPiAndGradualHandleBoundaries)
{
    EXPECT_NEAR(shahbaz::math::wrap_pi(3.14159265359F), -3.14159265359F, 1.0e-6F);
    EXPECT_NEAR(shahbaz::math::wrap_pi(-3.14159265359F), -3.14159265359F, 1.0e-6F);
    EXPECT_FLOAT_EQ(shahbaz::math::gradual(0.0F, 10.0F, 2.0F), 2.0F);
    EXPECT_FLOAT_EQ(shahbaz::math::constrain(12.0F, -1.0F, 1.0F), 1.0F);
    EXPECT_TRUE(shahbaz::math::isFinite(1.0F));
    EXPECT_FALSE(shahbaz::math::isFinite(std::numeric_limits<float>::infinity()));
}

TEST(AlphaFilter, StepResponseAndInvalidInputsAreSafe)
{
    shahbaz::math::AlphaFilter<float> filter;
    EXPECT_FLOAT_EQ(filter.update(0.0F, 0.01F), 0.0F);
    const float response = filter.update(1.0F, 0.01F, 0.1F);
    EXPECT_GT(response, 0.0F);
    EXPECT_LT(response, 1.0F);
    EXPECT_FLOAT_EQ(filter.update(std::numeric_limits<float>::quiet_NaN(), 0.01F), response);
    EXPECT_FLOAT_EQ(filter.update(std::numeric_limits<float>::infinity(), 0.01F), response);
    EXPECT_FLOAT_EQ(filter.update(1.0F, 0.0F), response);
    EXPECT_TRUE(std::isfinite(filter.update(2.0F, std::numeric_limits<float>::max(), 0.1F)));
}

TEST(AlphaFilter, LargeFiniteDtAndTauDoNotOverflowAlphaCalculation)
{
    shahbaz::math::AlphaFilter<float> filter;
    const float largest = std::numeric_limits<float>::max();

    EXPECT_FLOAT_EQ(filter.update(0.0F, 0.01F), 0.0F);
    const float response = filter.update(1.0F, largest, largest);
    EXPECT_NEAR(response, 0.5F, 1.0e-6F);
}

TEST(BiquadFilter, NotchAttenuatesItsCenterFrequency)
{
    constexpr float sample_rate_hz = 1000.0F;
    constexpr float notch_hz = 100.0F;
    shahbaz::math::NotchFilter filter;
    ASSERT_TRUE(filter.configure_notch(sample_rate_hz, notch_hz, 4.0F));
    float peak_output = 0.0F;
    for (int sample = 0; sample < 1000; ++sample) {
        const float input = std::sin(2.0F * 3.14159265359F * notch_hz * static_cast<float>(sample) / sample_rate_hz);
        const float output = filter.update(input);
        if (sample > 500) {
            peak_output = std::max(peak_output, std::fabs(output));
        }
    }
    EXPECT_LT(peak_output, 0.1F);
    EXPECT_TRUE(std::isfinite(filter.update(std::numeric_limits<float>::quiet_NaN())));
    EXPECT_TRUE(std::isfinite(filter.update(std::numeric_limits<float>::infinity())));
}

TEST(SlewRate, LimitsChangeAndHandlesZeroOrLargeDt)
{
    shahbaz::math::SlewRate<float> slew{2.0F, 0.0F};
    EXPECT_FLOAT_EQ(slew.update(10.0F, 0.1F), 0.2F);
    EXPECT_FLOAT_EQ(slew.update(10.0F, 0.0F), 0.2F);
    EXPECT_FLOAT_EQ(slew.update(10.0F, 1000.0F), 10.0F);
}

TEST(Integrator, TrapezoidalIntegrationOfConstantRate)
{
    shahbaz::math::Integrator integrator;
    const Vector3f first = integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F);
    const Vector3f second = integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F);
    EXPECT_NEAR(first.x + second.x, 0.2F, 1.0e-6F);
}

TEST(Integrator, RejectsInvalidAndZeroDtWithoutPoisoningState)
{
    shahbaz::math::Integrator integrator;
    const Vector3f first = integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F);
    EXPECT_TRUE(integrator.put(Vector3f{2.0F, 0.0F, 0.0F}, 0.0F).is_finite());
    EXPECT_TRUE(integrator.put(
        Vector3f{std::numeric_limits<float>::infinity(), 0.0F, 0.0F}, 0.1F).is_finite());
    EXPECT_TRUE(integrator.put(
        Vector3f{std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F}, 0.1F).is_finite());
    const Vector3f next = integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F);
    EXPECT_NEAR(first.x + next.x, 0.2F, 1.0e-6F);
}

TEST(Integrator, RejectsFiniteInputsThatWouldOverflowTheIncrement)
{
    shahbaz::math::Integrator integrator;
    const float huge_dt = std::numeric_limits<float>::max();
    EXPECT_TRUE(integrator.put(Vector3f{2.0F, 0.0F, 0.0F}, huge_dt).is_finite());
    EXPECT_NEAR(integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F).x, 0.1F, 1.0e-6F);
}

TEST(IntegratorConing, AppliesCrossSampleConingCorrection)
{
    shahbaz::math::IntegratorConing integrator;
    (void)integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F);
    const Vector3f corrected = integrator.put(Vector3f{0.0F, 1.0F, 0.0F}, 0.1F);
    EXPECT_GT(corrected.z, 0.0F);
}

TEST(IntegratorConing, AccumulatesConingCorrectionAcrossMultipleSamples)
{
    shahbaz::math::IntegratorConing integrator;
    const Vector3f first = integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F);
    const Vector3f second = integrator.put(Vector3f{0.0F, 1.0F, 0.0F}, 0.1F);
    const Vector3f third = integrator.put(Vector3f{0.0F, 0.0F, 1.0F}, 0.1F);

    EXPECT_NEAR(first.x, 0.1F, 1.0e-6F);
    EXPECT_NEAR(second.z, 7.0F / 2400.0F, 1.0e-6F);
    EXPECT_NEAR(third.x, 7.0F / 4800.0F, 1.0e-6F);
    EXPECT_NEAR(third.y, 0.05F - 19.0F / 4800.0F, 1.0e-6F);
    EXPECT_NEAR(third.z, 259.0F / 4800.0F, 1.0e-6F);
}

TEST(IntegratorConing, ResetClearsAccumulatedConingHistory)
{
    shahbaz::math::IntegratorConing integrator;
    (void)integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F);
    (void)integrator.put(Vector3f{0.0F, 1.0F, 0.0F}, 0.1F);

    integrator.reset();
    const Vector3f after_reset = integrator.put(Vector3f{0.0F, 1.0F, 0.0F}, 0.1F);

    EXPECT_NEAR(after_reset.x, 0.0F, 1.0e-7F);
    EXPECT_NEAR(after_reset.y, 0.1F, 1.0e-6F);
    EXPECT_NEAR(after_reset.z, 0.0F, 1.0e-7F);
}

TEST(IntegratorConing, InvalidSamplesDoNotChangeAccumulatedHistory)
{
    shahbaz::math::IntegratorConing integrator;
    (void)integrator.put(Vector3f{1.0F, 0.0F, 0.0F}, 0.1F);

    const float nan = std::numeric_limits<float>::quiet_NaN();
    const Vector3f invalid_rate = integrator.put(Vector3f{nan, 0.0F, 0.0F}, 0.1F);
    const Vector3f invalid_dt = integrator.put(Vector3f{0.0F, 1.0F, 0.0F}, 0.0F);
    const Vector3f next = integrator.put(Vector3f{0.0F, 1.0F, 0.0F}, 0.1F);

    EXPECT_FLOAT_EQ(invalid_rate.norm(), 0.0F);
    EXPECT_FLOAT_EQ(invalid_dt.norm(), 0.0F);
    EXPECT_NEAR(next.x, 0.05F, 1.0e-6F);
    EXPECT_NEAR(next.y, 0.05F, 1.0e-6F);
    EXPECT_NEAR(next.z, 7.0F / 2400.0F, 1.0e-6F);
}
