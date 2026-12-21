#include <cmath>
#include <gtest/gtest.h>
#include "shahbaz/sensor_calibration/Calibration.hpp"

TEST(SensorCalibration, AllTwentyFourRotationsAreProperOrthonormalMaps)
{
    using namespace shahbaz::sensor_calibration; using shahbaz::math::Vector3f;
    for (std::uint8_t i=0U;i<24U;++i) {
        const auto r=static_cast<Rotation>(i); Vector3f x{},y{},z{};
        ASSERT_TRUE(rotate({1,0,0},r,x)); ASSERT_TRUE(rotate({0,1,0},r,y)); ASSERT_TRUE(rotate({0,0,1},r,z));
        EXPECT_NEAR(x.norm(),1.0F,1e-6F); EXPECT_NEAR(y.norm(),1.0F,1e-6F); EXPECT_NEAR(z.norm(),1.0F,1e-6F);
        EXPECT_NEAR(x.dot(y),0.0F,1e-6F); EXPECT_NEAR(x.cross(y).dot(z),1.0F,1e-6F);
    }
}
TEST(SensorCalibration, DefaultMountAndBiasScaleAreApplied)
{
    shahbaz::sensor_calibration::AccelerometerCalibration accel;
    ASSERT_TRUE(accel.configure({1,2,3},{2,2,2})); shahbaz::math::Vector3f out{};
    ASSERT_TRUE(accel.apply({2,3,4},out)); EXPECT_FLOAT_EQ(out.x,2); EXPECT_FLOAT_EQ(out.y,-2); EXPECT_FLOAT_EQ(out.z,-2);
    EXPECT_FALSE(accel.configure({0,0,0},{1,0,1}));
    shahbaz::sensor_calibration::GyroscopeCalibration gyro; ASSERT_TRUE(gyro.configure({1,0,0}));
    ASSERT_TRUE(gyro.apply({2,3,4},out)); EXPECT_FLOAT_EQ(out.x,1); EXPECT_FLOAT_EQ(out.y,-3); EXPECT_FLOAT_EQ(out.z,-4);
}
TEST(SensorCalibration, BarometerReferenceReturnsRelativeAltitudeAndRejectsBadPressure)
{
    shahbaz::sensor_calibration::BarometerCalibration baro; float altitude=0;
    EXPECT_FALSE(baro.relative_altitude(100000.0F,altitude)); ASSERT_TRUE(baro.set_reference_pressure(101325.0F));
    ASSERT_TRUE(baro.relative_altitude(101325.0F,altitude)); EXPECT_NEAR(altitude,0.0F,1e-5F);
    EXPECT_FALSE(baro.set_reference_pressure(0.0F)); EXPECT_FALSE(baro.relative_altitude(NAN,altitude));
}
