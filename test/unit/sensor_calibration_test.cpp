#include <array>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "shahbaz/sensor_calibration/Calibration.hpp"

TEST(SensorCalibration, AllTwentyFourRotationsAreUniqueProperOrthonormalMaps)
{
    using namespace shahbaz::sensor_calibration;
    using shahbaz::math::Vector3f;

    std::array<std::array<float, 9>, 24> matrices{};
    for (std::uint8_t i = 0U; i < 24U; ++i) {
        const auto rotation = static_cast<Rotation>(i);
        Vector3f x{};
        Vector3f y{};
        Vector3f z{};

        ASSERT_TRUE(rotate({1.0F, 0.0F, 0.0F}, rotation, x));
        ASSERT_TRUE(rotate({0.0F, 1.0F, 0.0F}, rotation, y));
        ASSERT_TRUE(rotate({0.0F, 0.0F, 1.0F}, rotation, z));

        EXPECT_NEAR(x.norm(), 1.0F, 1.0e-6F);
        EXPECT_NEAR(y.norm(), 1.0F, 1.0e-6F);
        EXPECT_NEAR(z.norm(), 1.0F, 1.0e-6F);
        EXPECT_NEAR(x.dot(y), 0.0F, 1.0e-6F);
        EXPECT_NEAR(x.dot(z), 0.0F, 1.0e-6F);
        EXPECT_NEAR(y.dot(z), 0.0F, 1.0e-6F);
        EXPECT_NEAR(x.cross(y).dot(z), 1.0F, 1.0e-6F);

        // Store the three basis vectors as columns of the rotation matrix.
        matrices[i] = {x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z};
    }

    for (std::size_t i = 0U; i < matrices.size(); ++i) {
        for (std::size_t j = i + 1U; j < matrices.size(); ++j) {
            EXPECT_NE(matrices[i], matrices[j]) << "Duplicate rotations " << i << " and " << j;
        }
    }
}

TEST(SensorCalibration, DefaultMountAndBiasScaleAreApplied)
{
    using namespace shahbaz::sensor_calibration;
    using shahbaz::math::Vector3f;

    AccelerometerCalibration accel;
    ASSERT_TRUE(accel.configure({1.0F, 2.0F, 3.0F}, {2.0F, 2.0F, 2.0F}));
    Vector3f out{};

    ASSERT_TRUE(accel.apply({2.0F, 3.0F, 4.0F}, out));
    EXPECT_FLOAT_EQ(out.x, 2.0F);
    EXPECT_FLOAT_EQ(out.y, -2.0F);
    EXPECT_FLOAT_EQ(out.z, -2.0F);

    EXPECT_FALSE(accel.configure({0.0F, 0.0F, 0.0F}, {1.0F, 0.0F, 1.0F}));
    ASSERT_TRUE(accel.apply({2.0F, 3.0F, 4.0F}, out));
    EXPECT_FLOAT_EQ(out.x, 2.0F);
    EXPECT_FLOAT_EQ(out.y, -2.0F);
    EXPECT_FLOAT_EQ(out.z, -2.0F);

    GyroscopeCalibration gyro;
    ASSERT_TRUE(gyro.configure({1.0F, 0.0F, 0.0F}));
    ASSERT_TRUE(gyro.apply({2.0F, 3.0F, 4.0F}, out));
    EXPECT_FLOAT_EQ(out.x, 1.0F);
    EXPECT_FLOAT_EQ(out.y, -3.0F);
    EXPECT_FLOAT_EQ(out.z, -4.0F);
}

TEST(SensorCalibration, InvalidRotationAndNonFiniteVectorAreRejectedWithoutChangingOutput)
{
    using namespace shahbaz::sensor_calibration;
    using shahbaz::math::Vector3f;

    Vector3f out{7.0F, 8.0F, 9.0F};
    const Vector3f expected{7.0F, 8.0F, 9.0F};

    EXPECT_FALSE(rotate({NAN, 0.0F, 0.0F}, Rotation::R0, out));
    EXPECT_EQ(out.x, expected.x);
    EXPECT_EQ(out.y, expected.y);
    EXPECT_EQ(out.z, expected.z);

    EXPECT_FALSE(rotate({1.0F, 2.0F, 3.0F}, static_cast<Rotation>(25U), out));
    EXPECT_FALSE(rotate({1.0F, 2.0F, 3.0F}, static_cast<Rotation>(255U), out));
    EXPECT_EQ(out.x, expected.x);
    EXPECT_EQ(out.y, expected.y);
    EXPECT_EQ(out.z, expected.z);
}

TEST(SensorCalibration, AccelerometerAndGyroscopeRejectOverflowWithoutChangingOutput)
{
    using namespace shahbaz::sensor_calibration;
    using shahbaz::math::Vector3f;

    const float largest = std::numeric_limits<float>::max();
    Vector3f out{7.0F, 8.0F, 9.0F};

    AccelerometerCalibration accel{Rotation::R0};
    ASSERT_TRUE(accel.configure({}, {largest, 1.0F, 1.0F}));
    EXPECT_FALSE(accel.apply({2.0F, 0.0F, 0.0F}, out));
    EXPECT_EQ(out.x, 7.0F);
    EXPECT_EQ(out.y, 8.0F);
    EXPECT_EQ(out.z, 9.0F);

    GyroscopeCalibration gyro{Rotation::R0};
    ASSERT_TRUE(gyro.configure({-largest, 0.0F, 0.0F}));
    EXPECT_FALSE(gyro.apply({largest, 0.0F, 0.0F}, out));
    EXPECT_EQ(out.x, 7.0F);
    EXPECT_EQ(out.y, 8.0F);
    EXPECT_EQ(out.z, 9.0F);

    EXPECT_FALSE(gyro.configure({NAN, 0.0F, 0.0F}));
    EXPECT_FALSE(gyro.apply({INFINITY, 0.0F, 0.0F}, out));
    EXPECT_EQ(out.x, 7.0F);
    EXPECT_EQ(out.y, 8.0F);
    EXPECT_EQ(out.z, 9.0F);
}

TEST(SensorCalibration, BarometerReferenceAndRelativeAltitudeAreValidated)
{
    using shahbaz::sensor_calibration::BarometerCalibration;

    BarometerCalibration baro;
    float altitude = 42.0F;

    EXPECT_FALSE(baro.relative_altitude(100000.0F, altitude));
    EXPECT_FLOAT_EQ(altitude, 42.0F);

    ASSERT_TRUE(baro.set_reference_pressure(101325.0F));
    EXPECT_FALSE(baro.set_reference_pressure(0.0F));
    EXPECT_FALSE(baro.set_reference_pressure(NAN));
    ASSERT_TRUE(baro.relative_altitude(101325.0F, altitude));
    EXPECT_NEAR(altitude, 0.0F, 1.0e-5F);

    ASSERT_TRUE(baro.relative_altitude(100000.0F, altitude));
    EXPECT_NEAR(altitude, 110.9F, 0.5F);
    ASSERT_TRUE(baro.relative_altitude(102000.0F, altitude));
    EXPECT_LT(altitude, 0.0F);

    EXPECT_FALSE(baro.relative_altitude(NAN, altitude));
    EXPECT_FALSE(baro.relative_altitude(999.0F, altitude));
    EXPECT_FALSE(baro.relative_altitude(120001.0F, altitude));
}
