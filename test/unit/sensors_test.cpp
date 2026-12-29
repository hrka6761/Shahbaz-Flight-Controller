/**
 * @file sensors_test.cpp
 * @brief Host tests for sensor freshness, calibration, integration and uORB publication.
 */

#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/modules/sensors/Sensors.hpp"

namespace {

using shahbaz::msg::SensorAccel;
using shahbaz::msg::SensorBaro;
using shahbaz::msg::SensorGyro;
using shahbaz::modules::sensors::DataValidator;
using shahbaz::modules::sensors::DataValidatorConfig;
using shahbaz::modules::sensors::SensorValidators;
using shahbaz::modules::sensors::VehicleAirData;
using shahbaz::modules::sensors::VehicleIMU;
using shahbaz::sensor_calibration::AccelerometerCalibration;
using shahbaz::sensor_calibration::GyroscopeCalibration;
using shahbaz::sensor_calibration::Rotation;

SensorAccel make_accel(
    const std::uint64_t sample_time,
    const float x,
    const float y,
    const float z) noexcept
{
    SensorAccel sample{};
    sample.timestamp = sample_time;
    sample.timestamp_sample = sample_time;
    sample.xyz_m_s2[0U] = x;
    sample.xyz_m_s2[1U] = y;
    sample.xyz_m_s2[2U] = z;
    sample.valid = true;
    return sample;
}

SensorGyro make_gyro(
    const std::uint64_t sample_time,
    const float x,
    const float y,
    const float z) noexcept
{
    SensorGyro sample{};
    sample.timestamp = sample_time;
    sample.timestamp_sample = sample_time;
    sample.xyz_rad_s[0U] = x;
    sample.xyz_rad_s[1U] = y;
    sample.xyz_rad_s[2U] = z;
    sample.valid = true;
    return sample;
}

} // namespace

TEST(DataValidator, RejectsNanInfOutOfRangeFutureAndStaleSamples)
{
    DataValidator validator{};
    constexpr float minimum[1U]{-2.0F};
    constexpr float maximum[1U]{2.0F};
    const float valid[1U]{1.0F};
    const float nan_value[1U]{std::numeric_limits<float>::quiet_NaN()};
    const float inf_value[1U]{std::numeric_limits<float>::infinity()};
    const float outside[1U]{3.0F};

    EXPECT_TRUE(validator.check(valid, minimum, maximum, 1U, 100U, 100U));
    EXPECT_FALSE(validator.check(nan_value, minimum, maximum, 1U, 200U, 200U));
    EXPECT_FALSE(validator.check(inf_value, minimum, maximum, 1U, 300U, 300U));
    EXPECT_FALSE(validator.check(outside, minimum, maximum, 1U, 400U, 400U));
    EXPECT_FALSE(validator.check(valid, minimum, maximum, 1U, 500U, 499U));
    EXPECT_FALSE(validator.check(valid, minimum, maximum, 1U, 600U, 300600U));
    EXPECT_FALSE(validator.is_healthy(300600U));
}

TEST(DataValidator, RejectsOutOfOrderSampleTimeButRecoversOnNextNewSample)
{
    DataValidator validator{};
    constexpr float minimum[1U]{-10.0F};
    constexpr float maximum[1U]{10.0F};
    const float first[1U]{1.0F};
    const float reordered[1U]{2.0F};
    const float next[1U]{3.0F};
    ASSERT_TRUE(validator.check(first, minimum, maximum, 1U, 100U, 100U));
    EXPECT_FALSE(validator.check(reordered, minimum, maximum, 1U, 99U, 101U));
    EXPECT_TRUE(validator.check(next, minimum, maximum, 1U, 102U, 102U));
}

TEST(DataValidator, MarksRepeatedValuesUnhealthyBeforeThreeHundredMilliseconds)
{
    DataValidator validator{DataValidatorConfig{300000U, 300000U, 1.0e-5F}};
    constexpr float minimum[1U]{0.0F};
    constexpr float maximum[1U]{10.0F};
    const float unchanged[1U]{2.0F};

    ASSERT_TRUE(validator.check(unchanged, minimum, maximum, 1U, 1000U, 1000U));
    EXPECT_TRUE(validator.check(unchanged, minimum, maximum, 1U, 299999U, 299999U));
    EXPECT_FALSE(validator.check(unchanged, minimum, maximum, 1U, 301000U, 301000U));
    EXPECT_FALSE(validator.is_healthy(301000U));
}

TEST(DataValidator, DetectsDropoutFromPollWithoutAnotherSample)
{
    DataValidator validator{DataValidatorConfig{300000U, 500000U, 1.0e-6F}};
    constexpr float minimum[1U]{0.0F};
    constexpr float maximum[1U]{10.0F};
    const float first[1U]{1.0F};
    ASSERT_TRUE(validator.check(first, minimum, maximum, 1U, 100U, 100U));

    EXPECT_TRUE(validator.is_healthy(299999U));
    EXPECT_FALSE(validator.is_healthy(300100U));
}

TEST(SensorValidators, TracksStreamsIndependentlyAndSht30FailureDoesNotInvalidateBarometer)
{
    SensorValidators validators{DataValidatorConfig{300000U, 500000U, 1.0e-6F}};

    SensorBaro baro{};
    baro.timestamp = 100000U;
    baro.timestamp_sample = 100000U;
    baro.pressure_pa = 101325.0F;
    baro.temperature_c = 22.0F;
    baro.valid = true;
    ASSERT_TRUE(validators.validate(baro, 100000U));

    shahbaz::msg::SensorHygrometer hygrometer{};
    hygrometer.timestamp = 100000U;
    hygrometer.timestamp_sample = 100000U;
    hygrometer.temperature_c = NAN;
    hygrometer.humidity_rh = 50.0F;
    hygrometer.valid = true;
    EXPECT_FALSE(validators.validate(hygrometer, 100000U));

    const auto health = validators.status(100000U);
    EXPECT_TRUE(health.baro_valid);
    EXPECT_FALSE(health.hygrometer_valid);
}

TEST(SensorValidators, PublishesInvalidEnvironmentSampleWithoutAffectingBarometerTopic)
{
    shahbaz::test::HostMutex baro_data_mutex;
    shahbaz::test::HostMutex baro_callback_mutex;
    shahbaz::middleware::uorb::Topic<SensorBaro> baro_topic{
        shahbaz::msg::TopicId::SensorBaro, baro_data_mutex, baro_callback_mutex};
    shahbaz::middleware::uorb::Subscription<SensorBaro> baro_sub{baro_topic};

    shahbaz::test::HostMutex humidity_data_mutex;
    shahbaz::test::HostMutex humidity_callback_mutex;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::SensorHygrometer> humidity_topic{
        shahbaz::msg::TopicId::SensorHygrometer,
        humidity_data_mutex,
        humidity_callback_mutex};
    shahbaz::middleware::uorb::Subscription<shahbaz::msg::SensorHygrometer> humidity_sub{
        humidity_topic};

    SensorValidators validators{};
    SensorBaro baro{};
    baro.timestamp_sample = 1000U;
    baro.pressure_pa = 101325.0F;
    baro.temperature_c = 20.0F;
    baro.valid = true;
    ASSERT_TRUE(validators.validate_and_publish(baro, 1000U, baro_topic));

    shahbaz::msg::SensorHygrometer humidity{};
    humidity.timestamp_sample = 1000U;
    humidity.temperature_c = std::numeric_limits<float>::quiet_NaN();
    humidity.humidity_rh = 50.0F;
    humidity.valid = true;
    EXPECT_FALSE(validators.validate_and_publish(humidity, 1000U, humidity_topic));

    SensorBaro baro_copy{};
    shahbaz::msg::SensorHygrometer humidity_copy{};
    ASSERT_TRUE(baro_sub.update(baro_copy));
    ASSERT_TRUE(humidity_sub.update(humidity_copy));
    EXPECT_TRUE(baro_copy.valid);
    EXPECT_FALSE(humidity_copy.valid);
    EXPECT_TRUE(validators.status(1000U).baro_valid);
}

TEST(SensorValidators, StaleHygrometerPublishesInvalidWithoutInvalidatingFreshBarometer)
{
    shahbaz::test::HostMutex baro_data_mutex;
    shahbaz::test::HostMutex baro_callback_mutex;
    shahbaz::middleware::uorb::Topic<SensorBaro> baro_topic{
        shahbaz::msg::TopicId::SensorBaro, baro_data_mutex, baro_callback_mutex};
    shahbaz::middleware::uorb::Subscription<SensorBaro> baro_sub{baro_topic};

    shahbaz::test::HostMutex humidity_data_mutex;
    shahbaz::test::HostMutex humidity_callback_mutex;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::SensorHygrometer> humidity_topic{
        shahbaz::msg::TopicId::SensorHygrometer,
        humidity_data_mutex,
        humidity_callback_mutex};
    shahbaz::middleware::uorb::Subscription<shahbaz::msg::SensorHygrometer> humidity_sub{
        humidity_topic};

    SensorValidators validators{};
    SensorBaro baro{};
    baro.timestamp_sample = 1000U;
    baro.pressure_pa = 101325.0F;
    baro.temperature_c = 20.0F;
    baro.valid = true;
    ASSERT_TRUE(validators.validate_and_publish(baro, 1000U, baro_topic));

    shahbaz::msg::SensorHygrometer humidity{};
    humidity.timestamp_sample = 1000U;
    humidity.temperature_c = 24.0F;
    humidity.humidity_rh = 45.0F;
    humidity.valid = true;
    ASSERT_TRUE(validators.validate_and_publish(humidity, 1000U, humidity_topic));

    baro.timestamp_sample = 200000U;
    baro.pressure_pa = 101323.0F;
    baro.temperature_c = 20.2F;
    ASSERT_TRUE(validators.validate_and_publish(baro, 200000U, baro_topic));

    // The hygrometer has not published for 250 ms, but the barometer is fresh.
    EXPECT_FALSE(validators.poll(251000U, baro_topic));
    EXPECT_TRUE(validators.poll(251000U, humidity_topic));
    EXPECT_FALSE(validators.poll(251001U, humidity_topic));

    SensorBaro baro_copy{};
    shahbaz::msg::SensorHygrometer humidity_copy{};
    ASSERT_TRUE(baro_sub.update(baro_copy));
    ASSERT_TRUE(humidity_sub.update(humidity_copy));
    EXPECT_TRUE(baro_copy.valid);
    EXPECT_FALSE(humidity_copy.valid);

    const auto health = validators.status(251000U);
    EXPECT_TRUE(health.baro_valid);
    EXPECT_FALSE(health.hygrometer_valid);
}

TEST(SensorValidators, ValidatesTofRangeStatusQualityAndConfiguredRange)
{
    SensorValidators validators{};
    shahbaz::msg::DistanceSensor tof{};
    tof.timestamp_sample = 1000U;
    tof.current_distance_m = 0.75F;
    tof.min_distance_m = 0.05F;
    tof.max_distance_m = 2.0F;
    tof.signal_quality = 80U;
    tof.range_status = 0U;
    tof.valid = true;

    ASSERT_TRUE(validators.validate(tof, 1000U));
    tof.timestamp_sample = 2000U;
    tof.range_status = 4U;
    EXPECT_FALSE(validators.validate(tof, 2000U));
    EXPECT_FALSE(tof.valid);
}

TEST(VehicleIMU, AppliesNinetyDegreeBoardRotationAndIntegratesOneKilohertzSamples)
{
    VehicleIMU imu{
        AccelerometerCalibration{Rotation::R4},
        GyroscopeCalibration{Rotation::R4}
    };

    auto accel = make_accel(1000000U, 0.0F, 0.0F, 9.0F);
    auto gyro = make_gyro(1000000U, 0.0F, 0.0F, 0.0F);
    shahbaz::msg::SensorCombined combined{};

    ASSERT_TRUE(imu.process(accel, gyro, 1000100U, combined));
    EXPECT_NEAR(combined.accel_m_s2[0U], 0.0F, 1.0e-6F);
    EXPECT_NEAR(combined.accel_m_s2[1U], 9.0F, 1.0e-6F);
    EXPECT_NEAR(combined.accel_m_s2[2U], 0.0F, 1.0e-6F);
    EXPECT_FLOAT_EQ(combined.gyro_integral_dt_s, 0.0F);
    EXPECT_FLOAT_EQ(combined.delta_angle_rad[0U], 0.0F);
    EXPECT_FLOAT_EQ(combined.delta_velocity_m_s[1U], 0.0F);

    accel = make_accel(1001000U, 0.0F, 0.0F, 11.0F);
    gyro = make_gyro(1001000U, 0.0F, 0.0F, 2.0F);
    ASSERT_TRUE(imu.process(accel, gyro, 1001100U, combined));

    EXPECT_NEAR(combined.gyro_rad[1U], 2.0F, 1.0e-6F);
    EXPECT_NEAR(combined.gyro_integral_dt_s, 0.001F, 1.0e-7F);
    EXPECT_NEAR(combined.delta_angle_rad[1U], 0.001F, 1.0e-7F);
    EXPECT_NEAR(combined.delta_velocity_m_s[1U], 0.010F, 1.0e-6F);
    EXPECT_TRUE(combined.valid);
}

TEST(VehicleIMU, RejectsMismatchedStaleClippedAndNonmonotonicSamples)
{
    VehicleIMU imu{};
    auto accel = make_accel(1000000U, 0.0F, 0.0F, 9.8F);
    auto gyro = make_gyro(1000000U, 0.0F, 0.0F, 0.0F);
    shahbaz::msg::SensorCombined combined{};

    ASSERT_TRUE(imu.process(accel, gyro, 1000000U, combined));

    gyro.timestamp_sample = 1001000U;
    EXPECT_FALSE(imu.process(accel, gyro, 1001000U, combined));
    EXPECT_FALSE(combined.valid);

    gyro = make_gyro(1000000U, 0.0F, 0.0F, 0.0F);
    accel.clipping = true;
    EXPECT_FALSE(imu.process(accel, gyro, 1001000U, combined));
    accel.clipping = false;

    EXPECT_FALSE(imu.process(accel, gyro, 1300000U, combined));
    EXPECT_FALSE(combined.valid);
}

TEST(VehicleIMU, RebaselinesAfterAnExcessiveIntegrationGap)
{
    VehicleIMU imu{};
    auto accel = make_accel(1000000U, 0.0F, 0.0F, 9.8F);
    auto gyro = make_gyro(1000000U, 0.0F, 0.0F, 1.0F);
    shahbaz::msg::SensorCombined combined{};

    ASSERT_TRUE(imu.process(accel, gyro, 1000000U, combined));
    accel = make_accel(1020000U, 0.0F, 0.0F, 9.8F);
    gyro = make_gyro(1020000U, 0.0F, 0.0F, 1.0F);
    EXPECT_FALSE(imu.process(accel, gyro, 1020000U, combined));

    accel = make_accel(1021000U, 0.0F, 0.0F, 9.8F);
    gyro = make_gyro(1021000U, 0.0F, 0.0F, 1.0F);
    ASSERT_TRUE(imu.process(accel, gyro, 1021000U, combined));
    EXPECT_NEAR(combined.gyro_integral_dt_s, 0.001F, 1.0e-7F);
}

TEST(VehicleAirData, ConvertsTwelvePascalPressureDropToAboutOneMeter)
{
    VehicleAirData air{};
    ASSERT_TRUE(air.set_ground_reference(101325.0F));

    SensorBaro baro{};
    baro.timestamp = 1000000U;
    baro.timestamp_sample = 1000000U;
    baro.pressure_pa = 101313.0F;
    baro.temperature_c = 20.0F;
    baro.valid = true;

    shahbaz::msg::VehicleAirData output{};
    ASSERT_TRUE(air.process(baro, 1000100U, output));
    EXPECT_NEAR(output.baro_alt_rel_m, 1.0F, 0.2F);
    EXPECT_FLOAT_EQ(output.pressure_pa, baro.pressure_pa);
    EXPECT_FLOAT_EQ(output.temperature_c, baro.temperature_c);
}

TEST(VehicleAirData, RequiresExplicitFreshReferenceAndRejectsBadPressureOrTemperature)
{
    VehicleAirData air{};
    SensorBaro baro{};
    baro.timestamp_sample = 100U;
    baro.pressure_pa = 101325.0F;
    baro.temperature_c = 20.0F;
    baro.valid = true;

    shahbaz::msg::VehicleAirData output{};
    EXPECT_FALSE(air.process(baro, 100U, output));
    ASSERT_TRUE(air.set_ground_reference(baro, 100U));
    EXPECT_TRUE(air.process(baro, 101U, output));

    baro.timestamp_sample = 200U;
    baro.temperature_c = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(air.process(baro, 200U, output));
    EXPECT_FALSE(output.valid);

    baro.temperature_c = 20.0F;
    baro.pressure_pa = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(air.process(baro, 200U, output));

    baro.pressure_pa = 101325.0F;
    EXPECT_FALSE(air.process(baro, 300100U, output));
}

TEST(SensorPipeline, PublishesCombinedImuAndAirDataThroughTypedUorbTopics)
{
    shahbaz::test::HostMutex combined_data_mutex;
    shahbaz::test::HostMutex combined_callback_mutex;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::SensorCombined> combined_topic{
        shahbaz::msg::TopicId::SensorCombined,
        combined_data_mutex,
        combined_callback_mutex
    };
    shahbaz::middleware::uorb::Subscription<shahbaz::msg::SensorCombined> combined_sub{
        combined_topic
    };

    shahbaz::test::HostMutex air_data_mutex;
    shahbaz::test::HostMutex air_callback_mutex;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::VehicleAirData> air_topic{
        shahbaz::msg::TopicId::VehicleAirData,
        air_data_mutex,
        air_callback_mutex
    };
    shahbaz::middleware::uorb::Subscription<shahbaz::msg::VehicleAirData> air_sub{
        air_topic
    };

    VehicleIMU imu{
        AccelerometerCalibration{Rotation::R0},
        GyroscopeCalibration{Rotation::R0}
    };
    auto accel = make_accel(1000000U, 0.0F, 0.0F, 9.8F);
    auto gyro = make_gyro(1000000U, 0.0F, 0.0F, 1.0F);
    shahbaz::msg::SensorCombined combined{};
    bool published = true;
    ASSERT_TRUE(imu.process_and_publish(
        accel, gyro, 1000100U, combined_topic, combined, &published));
    EXPECT_FALSE(published);
    shahbaz::msg::SensorCombined combined_copy{};
    EXPECT_FALSE(combined_sub.update(combined_copy));

    // Four 1 ms integration intervals are combined into one 4 ms output.
    for (std::uint64_t sample_time = 1001000U;
         sample_time <= 1004000U;
         sample_time += 1000U) {
        accel = make_accel(sample_time, 0.0F, 0.0F, 9.8F);
        gyro = make_gyro(sample_time, 0.0F, 0.0F, 1.0F);
        ASSERT_TRUE(imu.process_and_publish(
            accel, gyro, sample_time + 100U, combined_topic, combined, &published));
        EXPECT_EQ(published, sample_time == 1004000U);
    }
    ASSERT_TRUE(combined_sub.update(combined_copy));
    EXPECT_TRUE(combined_copy.valid);
    EXPECT_EQ(combined_copy.timestamp_sample, 1000000U);
    EXPECT_NEAR(combined_copy.gyro_integral_dt_s, 0.004F, 1.0e-7F);
    EXPECT_NEAR(combined_copy.delta_angle_rad[2U], 0.004F, 1.0e-6F);
    EXPECT_NEAR(combined_copy.delta_velocity_m_s[2U], 0.0392F, 1.0e-5F);
    EXPECT_FALSE(combined_sub.update(combined_copy));

    // A bad sample is published immediately as invalid and restarts the baseline.
    accel = make_accel(1006000U, 0.0F, 0.0F, 9.8F);
    gyro = make_gyro(1007000U, 0.0F, 0.0F, 1.0F);
    EXPECT_FALSE(imu.process_and_publish(
        accel, gyro, 1007100U, combined_topic, combined, &published));
    EXPECT_TRUE(combined_sub.update(combined_copy));
    EXPECT_FALSE(combined_copy.valid);

    VehicleAirData air{};
    ASSERT_TRUE(air.set_ground_reference(101325.0F));
    SensorBaro baro{};
    baro.timestamp_sample = 2000000U;
    baro.pressure_pa = 101313.0F;
    baro.temperature_c = 20.0F;
    baro.valid = true;
    shahbaz::msg::VehicleAirData air_output{};
    ASSERT_TRUE(air.process_and_publish(baro, 2000100U, air_topic, air_output));
    shahbaz::msg::VehicleAirData air_copy{};
    EXPECT_TRUE(air_sub.update(air_copy));
    EXPECT_TRUE(air_copy.valid);
    EXPECT_NEAR(air_copy.baro_alt_rel_m, 1.0F, 0.2F);
}
