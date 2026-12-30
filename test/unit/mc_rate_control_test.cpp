/**
 * @file mc_rate_control_test.cpp
 * @brief Three-axis rate-control unit and uORB/WorkQueue integration tests.
 */
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <thread>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/modules/mc_rate_control/RateControlModule.hpp"

namespace {

using shahbaz::math::Vector3f;
using shahbaz::msg::ActuatorArmed;
using shahbaz::msg::ControlAllocatorStatus;
using shahbaz::msg::SensorCombined;
using shahbaz::msg::VehicleControlMode;
using shahbaz::msg::VehicleLandDetected;
using shahbaz::msg::VehicleRatesSetpoint;
using shahbaz::msg::VehicleTorqueSetpoint;
using shahbaz::modules::mc_rate_control::RateControlConfig;
using shahbaz::modules::mc_rate_control::RateControlCore;
using shahbaz::modules::mc_rate_control::RateControlTiming;
using shahbaz::modules::mc_rate_control::RateControlModule;
using shahbaz::platform::hrt_abstime;
using shahbaz::test::FakeClock;
using shahbaz::test::HostMutex;
using shahbaz::test::HostIsrCriticalSection;
using shahbaz::middleware::uorb::Topic;
using shahbaz::middleware::work_queue::WorkQueue;
using shahbaz::middleware::work_queue::WorkQueueStatus;

constexpr std::uint64_t kMaxAgeUs = 20000U;

SensorCombined make_imu(
    const std::uint64_t timestamp_us,
    const Vector3f rate = {},
    const float dt_s = 0.004F)
{
    SensorCombined sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.gyro_rad[0U] = rate.x;
    sample.gyro_rad[1U] = rate.y;
    sample.gyro_rad[2U] = rate.z;
    sample.accel_m_s2[0U] = 0.0F;
    sample.accel_m_s2[1U] = 0.0F;
    sample.accel_m_s2[2U] = -9.80665F;
    sample.gyro_integral_dt_s = dt_s;
    sample.accel_integral_dt_s = dt_s;
    sample.valid_flags = 0x03U;
    sample.valid = true;
    return sample;
}

VehicleRatesSetpoint make_setpoint(
    const std::uint64_t timestamp_us,
    const Vector3f rate = {0.2F, -0.1F, 0.05F})
{
    VehicleRatesSetpoint sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.roll_rad_s = rate.x;
    sample.pitch_rad_s = rate.y;
    sample.yaw_rad_s = rate.z;
    sample.valid = true;
    return sample;
}

ControlAllocatorStatus make_allocation(
    const std::uint64_t timestamp_us,
    const std::uint8_t saturation_flags = 0U)
{
    ControlAllocatorStatus sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.saturation_flags = saturation_flags;
    sample.limiting_scale = 1.0F;
    sample.achieved_thrust = 0.4F;
    sample.valid = true;
    return sample;
}

VehicleLandDetected make_land(
    const std::uint64_t timestamp_us,
    const bool landed = false)
{
    VehicleLandDetected sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.landed = landed;
    sample.valid = true;
    return sample;
}

ActuatorArmed make_armed(
    const std::uint64_t timestamp_us,
    const bool armed = true)
{
    ActuatorArmed sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.armed = armed;
    sample.valid = true;
    return sample;
}

VehicleControlMode make_control_mode(
    const std::uint64_t timestamp_us,
    const bool rates_enabled = true)
{
    VehicleControlMode sample{};
    sample.timestamp = timestamp_us;
    sample.timestamp_sample = timestamp_us;
    sample.rates_enabled = rates_enabled;
    sample.valid = true;
    return sample;
}

hrt_abstime fake_now(void* context) noexcept
{
    return static_cast<FakeClock*>(context)->now();
}

struct FaultRecorder final {
    std::uint32_t calls{0U};
    bool failed{false};
    std::uint64_t timestamp_us{0U};
};

void record_fault(void* context, const bool failed, const std::uint64_t timestamp_us) noexcept
{
    auto* recorder = static_cast<FaultRecorder*>(context);
    ++recorder->calls;
    recorder->failed = failed;
    recorder->timestamp_us = timestamp_us;
}

void noop_topic_callback(void*) noexcept {}

void publish_inputs(
    Topic<SensorCombined>& imu_topic,
    Topic<VehicleRatesSetpoint>& setpoint_topic,
    Topic<ControlAllocatorStatus>& allocation_topic,
    Topic<VehicleLandDetected>& land_topic,
    Topic<ActuatorArmed>& armed_topic,
    Topic<VehicleControlMode>& control_mode_topic,
    const std::uint64_t timestamp_us,
    const bool armed = true,
    const bool rates_enabled = true,
    const Vector3f setpoint = {0.2F, -0.1F, 0.05F})
{
    (void)setpoint_topic.publish(make_setpoint(timestamp_us, setpoint));
    (void)allocation_topic.publish(make_allocation(timestamp_us));
    (void)land_topic.publish(make_land(timestamp_us));
    (void)armed_topic.publish(make_armed(timestamp_us, armed));
    (void)control_mode_topic.publish(make_control_mode(timestamp_us, rates_enabled));
    (void)imu_topic.publish(make_imu(timestamp_us));
}

} // namespace

TEST(RateControlCore, MatchesPidAndFeedForwardEquationToOneE4)
{
    RateControlConfig config{};
    config.controller.kp = {1.0F, 1.0F, 1.0F};
    config.controller.ki = {0.5F, 0.0F, 0.0F};
    config.controller.kff = {0.1F, 0.0F, 0.0F};
    config.controller.max_rate_error = 10.0F;
    config.controller.max_torque = 1.0F;
    config.derivative_filter_tau_s = 0.0F;

    RateControlCore core{config};
    ASSERT_TRUE(core.valid_config());

    constexpr std::uint64_t timestamp = 100000U;
    VehicleTorqueSetpoint torque{};
    ASSERT_TRUE(core.update(
        make_imu(timestamp, {}, 0.004F),
        make_setpoint(timestamp, {0.2F, -0.1F, 0.05F}),
        make_land(timestamp),
        make_allocation(timestamp),
        timestamp + 10U,
        torque));

    const float integral_increment = 0.5F * 0.2F * 0.004F *
                                      (1.0F - std::fabs(0.2F) / 10.0F);
    const float expected_roll = 1.0F * 0.2F + integral_increment + 0.1F * 0.2F;
    EXPECT_NEAR(torque.xyz[0U], expected_roll, 1.0e-4F);
    EXPECT_NEAR(torque.xyz[1U], -0.1F, 1.0e-4F);
    EXPECT_NEAR(torque.xyz[2U], 0.05F, 1.0e-4F);
    EXPECT_EQ(torque.timestamp_sample, timestamp);
    EXPECT_TRUE(torque.valid);
}

TEST(RateControlCore, FiltersDerivativeOfMeasuredRateAndAppliesDTerm)
{
    RateControlConfig config{};
    config.controller.kp = {0.0F, 0.0F, 0.0F};
    config.controller.kd = {0.01F, 0.0F, 0.0F};
    config.controller.max_rate_error = 5.0F;
    config.controller.max_torque = 1.0F;
    config.derivative_filter_tau_s = 0.0F;
    RateControlCore core{config};

    VehicleTorqueSetpoint torque{};
    constexpr std::uint64_t first = 100000U;
    ASSERT_TRUE(core.update(make_imu(first, {0.0F, 0.0F, 0.0F}),
                            make_setpoint(first, {0.0F, 0.0F, 0.0F}),
                            make_land(first), make_allocation(first),
                            first, torque));
    EXPECT_NEAR(torque.xyz[0U], 0.0F, 1.0e-6F);

    constexpr std::uint64_t second = first + 4000U;
    ASSERT_TRUE(core.update(make_imu(second, {0.1F, 0.0F, 0.0F}),
                            make_setpoint(second, {0.0F, 0.0F, 0.0F}),
                            make_land(second), make_allocation(second),
                            second, torque));
    // d(rate)/dt = (0.1 - 0) / 0.004 = 25 rad/s^2.
    EXPECT_NEAR(torque.xyz[0U], -0.25F, 1.0e-4F);
}

TEST(RateControlCore, DirectionalAllocatorSaturationBlocksOnlyIntegralGrowthIntoLimit)
{
    RateControlConfig config{};
    config.controller.ki = {1.0F, 1.0F, 1.0F};
    config.controller.max_rate_error = 10.0F;
    config.controller.max_torque = 1.0F;
    RateControlCore core{config};

    constexpr std::uint64_t timestamp = 200000U;
    VehicleTorqueSetpoint torque{};
    ASSERT_TRUE(core.update(make_imu(timestamp),
                            make_setpoint(timestamp, {1.0F, -1.0F, 0.0F}),
                            make_land(timestamp),
                            make_allocation(timestamp, 0x03U),
                            timestamp, torque));
    EXPECT_FLOAT_EQ(core.integral().x, 0.0F);
    EXPECT_FLOAT_EQ(core.integral().y, 0.0F);
    EXPECT_FLOAT_EQ(core.integral().z, 0.0F);
}

TEST(RateControlCore, LandedStateResetsIntegral)
{
    RateControlConfig config{};
    config.controller.ki = {1.0F, 1.0F, 1.0F};
    config.controller.max_rate_error = 10.0F;
    config.controller.max_torque = 1.0F;
    RateControlCore core{config};

    VehicleTorqueSetpoint torque{};
    ASSERT_TRUE(core.update(make_imu(100000U),
                            make_setpoint(100000U, {1.0F, 0.5F, -0.5F}),
                            make_land(100000U, false),
                            make_allocation(100000U),
                            100000U, torque));
    EXPECT_GT(core.integral().x, 0.0F);

    ASSERT_TRUE(core.update(make_imu(104000U),
                            make_setpoint(104000U, {1.0F, 0.5F, -0.5F}),
                            make_land(104000U, true),
                            make_allocation(104000U),
                            104000U, torque));
    EXPECT_FLOAT_EQ(core.integral().x, 0.0F);
    EXPECT_FLOAT_EQ(core.integral().y, 0.0F);
    EXPECT_FLOAT_EQ(core.integral().z, 0.0F);
}

TEST(RateControlCore, RejectsInvalidDtNaNAndStaleOrFutureInputs)
{
    RateControlCore core{};
    VehicleTorqueSetpoint torque{};
    constexpr std::uint64_t timestamp = 300000U;

    EXPECT_FALSE(core.update(make_imu(timestamp, {}, 0.0F),
                             make_setpoint(timestamp), make_land(timestamp),
                             make_allocation(timestamp), timestamp, torque));
    EXPECT_FALSE(torque.valid);

    auto invalid_imu = make_imu(timestamp);
    invalid_imu.gyro_rad[1U] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(core.update(invalid_imu, make_setpoint(timestamp),
                             make_land(timestamp), make_allocation(timestamp),
                             timestamp, torque));
    EXPECT_FALSE(torque.valid);

    EXPECT_FALSE(core.update(make_imu(timestamp), make_setpoint(timestamp),
                             make_land(timestamp), make_allocation(timestamp),
                             timestamp + kMaxAgeUs + 1U, torque));
    EXPECT_FALSE(torque.valid);

    EXPECT_FALSE(core.update(make_imu(timestamp + 100U), make_setpoint(timestamp),
                             make_land(timestamp), make_allocation(timestamp),
                             timestamp, torque));
    EXPECT_FALSE(torque.valid);
}

TEST(RateControlCore, RejectsDuplicateOutOfOrderAndMismatchedImuIntervals)
{
    RateControlCore core{};
    VehicleTorqueSetpoint torque{};
    constexpr std::uint64_t first = 400000U;
    ASSERT_TRUE(core.update(make_imu(first),
                            make_setpoint(first), make_land(first),
                            make_allocation(first), first, torque));

    EXPECT_FALSE(core.update(make_imu(first),
                             make_setpoint(first), make_land(first),
                             make_allocation(first), first, torque));
    EXPECT_FALSE(torque.valid);

    RateControlCore fresh_core{};
    ASSERT_TRUE(fresh_core.update(make_imu(first),
                                  make_setpoint(first), make_land(first),
                                  make_allocation(first), first, torque));
    EXPECT_FALSE(fresh_core.update(make_imu(first + 4000U, {}, 0.001F),
                                   make_setpoint(first + 4000U),
                                   make_land(first + 4000U),
                                   make_allocation(first + 4000U),
                                   first + 4000U, torque));
}

TEST(RateControlCore, InvalidConfigurationFailsClosed)
{
    RateControlConfig config{};
    config.derivative_filter_tau_s = -1.0F;
    RateControlCore invalid{config};
    EXPECT_FALSE(invalid.valid_config());

    VehicleTorqueSetpoint torque{};
    EXPECT_FALSE(invalid.update(make_imu(100U), make_setpoint(100U),
                                make_land(100U), make_allocation(100U),
                                100U, torque));
    EXPECT_FALSE(torque.valid);
}

TEST(RateControlTiming, MeasuresSampleJitterAndExecutionOverruns)
{
    HostIsrCriticalSection timing_critical;
    RateControlTiming timing{timing_critical, 1000U};
    ASSERT_TRUE(timing.valid());

    timing.record(10000U, 10100U);
    auto sample = timing.snapshot();
    EXPECT_TRUE(sample.valid);
    EXPECT_EQ(sample.nominal_period_us, 1000U);
    EXPECT_EQ(sample.sample_count, 1U);
    EXPECT_FALSE(sample.period_valid);
    EXPECT_EQ(sample.max_execution_us, 100U);
    EXPECT_EQ(sample.overrun_count, 0U);

    // 1020 us start-to-start interval: 20 us jitter and a period overrun.
    timing.record(11020U, 11120U);
    // 1250 us execution: a separate execution overrun; the sample interval is 980 us.
    timing.record(12000U, 13250U);

    sample = timing.snapshot();
    EXPECT_EQ(sample.sample_count, 3U);
    EXPECT_TRUE(sample.period_valid);
    EXPECT_EQ(sample.last_period_us, 980U);
    EXPECT_EQ(sample.max_jitter_us, 20U);
    EXPECT_EQ(sample.max_execution_us, 1250U);
    EXPECT_EQ(sample.period_overrun_count, 1U);
    EXPECT_EQ(sample.execution_overrun_count, 1U);
    EXPECT_EQ(sample.overrun_count, 2U);
    EXPECT_EQ(sample.clock_error_count, 0U);
}

TEST(RateControlTiming, ClockRegressionInvalidatesOneIntervalAndRebaselines)
{
    HostIsrCriticalSection timing_critical;
    RateControlTiming timing{timing_critical, 1000U};
    timing.record(20000U, 20020U);
    timing.record(19000U, 19020U);

    auto sample = timing.snapshot();
    EXPECT_EQ(sample.sample_count, 2U);
    EXPECT_EQ(sample.clock_error_count, 1U);
    EXPECT_FALSE(sample.period_valid);

    timing.record(20000U, 20020U);
    sample = timing.snapshot();
    EXPECT_EQ(sample.clock_error_count, 1U);
    EXPECT_TRUE(sample.period_valid);
    EXPECT_EQ(sample.last_period_us, 1000U);
    EXPECT_EQ(sample.max_jitter_us, 0U);
}

TEST(RateControlTiming, ConcurrentSnapshotsRemainCoherentDuringRecording)
{
    HostIsrCriticalSection timing_critical;
    RateControlTiming timing{timing_critical, 1000U};
    std::atomic<bool> writer_done{false};
    std::atomic<bool> reader_ready{false};
    std::atomic<bool> invalid_snapshot{false};
    std::atomic<std::uint32_t> snapshot_count{0U};

    std::thread reader([&]() {
        std::uint32_t previous_count = 0U;
        reader_ready.store(true, std::memory_order_release);
        while (!writer_done.load(std::memory_order_acquire)) {
            const auto sample = timing.snapshot();
            if (!sample.valid || sample.sample_count < previous_count ||
                (sample.period_valid && sample.sample_count < 2U)) {
                invalid_snapshot.store(true, std::memory_order_release);
            }
            previous_count = sample.sample_count;
            snapshot_count.fetch_add(1U, std::memory_order_relaxed);
        }
    });

    while (!reader_ready.load(std::memory_order_acquire) ||
           snapshot_count.load(std::memory_order_relaxed) == 0U) {
        std::this_thread::yield();
    }

    std::uint64_t start_us = 100000U;
    constexpr std::uint32_t kSamples = 100000U;
    for (std::uint32_t index = 0U; index < kSamples; ++index) {
        timing.record(start_us, start_us + 50U);
        start_us += 1000U;
        if ((index & 0x7FU) == 0U) {
            std::this_thread::yield();
        }
    }
    writer_done.store(true, std::memory_order_release);
    reader.join();

    const auto sample = timing.snapshot();
    EXPECT_FALSE(invalid_snapshot.load(std::memory_order_acquire));
    EXPECT_GT(snapshot_count.load(std::memory_order_relaxed), 0U);
    EXPECT_EQ(sample.sample_count, kSamples);
    EXPECT_TRUE(sample.period_valid);
    EXPECT_EQ(sample.last_period_us, 1000U);
    EXPECT_EQ(sample.max_jitter_us, 0U);
    EXPECT_EQ(sample.overrun_count, 0U);
    EXPECT_EQ(sample.clock_error_count, 0U);
}

TEST(RateControlTiming, RejectsZeroNominalPeriod)
{
    HostIsrCriticalSection timing_critical;
    RateControlTiming timing{timing_critical, 0U};
    EXPECT_FALSE(timing.valid());
    timing.record(100U, 200U);
    const auto sample = timing.snapshot();
    EXPECT_FALSE(sample.valid);
    EXPECT_EQ(sample.sample_count, 0U);
}

TEST(RateControlModule, CallbackPublishesTorqueOnlyFromFreshArmedRateLoop)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(100000U);
    WorkQueue rate_queue{queue_mutex};
    HostIsrCriticalSection timing_critical;

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> allocation_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> land_topic{
        shahbaz::msg::TopicId::VehicleLandDetected, topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> control_mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleTorqueSetpoint> torque_topic{
        shahbaz::msg::TopicId::VehicleTorqueSetpoint, topic_data_mutex, topic_callback_mutex};

    RateControlModule::RuntimeConfig config{};
    config.control.controller.kp = {1.0F, 1.0F, 1.0F};
    config.control.controller.max_torque = 1.0F;
    config.control.derivative_filter_tau_s = 0.0F;
    config.update_interval_us = 4000U;
    config.nominal_period_us = 4000U;
    FaultRecorder fault{};

    RateControlModule module{
        rate_queue, &fake_now, &clock,
        imu_topic, setpoint_topic, allocation_topic, land_topic,
        armed_topic, control_mode_topic, torque_topic,
        config, timing_critical, &record_fault, &fault};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(rate_queue.run_one(clock.now())); // No data yet: invalid output, no false armed fault.
    EXPECT_FALSE(module.control_failure());

    publish_inputs(imu_topic, setpoint_topic, allocation_topic, land_topic,
                   armed_topic, control_mode_topic, clock.now());
    ASSERT_TRUE(rate_queue.run_one(clock.now()));
    EXPECT_TRUE(module.last_update_valid());
    EXPECT_FALSE(module.control_failure());
    EXPECT_EQ(fault.calls, 0U);

    VehicleTorqueSetpoint torque{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(torque_topic.copy(torque, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    ASSERT_TRUE(torque.valid);
    EXPECT_NEAR(torque.xyz[0U], 0.2F, 1.0e-4F);
    EXPECT_NEAR(torque.xyz[1U], -0.1F, 1.0e-4F);
    EXPECT_NEAR(torque.xyz[2U], 0.05F, 1.0e-4F);

    auto timing = module.timing_snapshot();
    EXPECT_EQ(timing.sample_count, 1U);
    EXPECT_FALSE(timing.period_valid);

    clock.advance_us(4000U);
    publish_inputs(imu_topic, setpoint_topic, allocation_topic, land_topic,
                   armed_topic, control_mode_topic, clock.now());
    ASSERT_TRUE(rate_queue.run_one(clock.now()));

    timing = module.timing_snapshot();
    EXPECT_EQ(timing.sample_count, 2U);
    EXPECT_TRUE(timing.period_valid);
    EXPECT_EQ(timing.last_period_us, 4000U);
    EXPECT_EQ(timing.max_jitter_us, 0U);
    EXPECT_EQ(timing.overrun_count, 0U);
    EXPECT_EQ(timing.clock_error_count, 0U);
}

TEST(RateControlModule, DisarmedOrDisabledRateLoopResetsAndPublishesInvalidTorque)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(200000U);
    WorkQueue queue{queue_mutex};
    HostIsrCriticalSection timing_critical;

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> allocation_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> land_topic{
        shahbaz::msg::TopicId::VehicleLandDetected, topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> control_mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleTorqueSetpoint> torque_topic{
        shahbaz::msg::TopicId::VehicleTorqueSetpoint, topic_data_mutex, topic_callback_mutex};

    FaultRecorder fault{};
    RateControlModule module{
        queue, &fake_now, &clock,
        imu_topic, setpoint_topic, allocation_topic, land_topic,
        armed_topic, control_mode_topic, torque_topic,
        RateControlModule::RuntimeConfig{}, timing_critical, &record_fault, &fault};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    publish_inputs(imu_topic, setpoint_topic, allocation_topic, land_topic,
                   armed_topic, control_mode_topic, clock.now(), false, true);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());
    EXPECT_FALSE(module.control_failure());

    publish_inputs(imu_topic, setpoint_topic, allocation_topic, land_topic,
                   armed_topic, control_mode_topic, clock.now(), true, false);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_FALSE(module.last_update_valid());
    EXPECT_FALSE(module.control_failure());

    VehicleTorqueSetpoint torque{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(torque_topic.copy(torque, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(torque.valid);
}

TEST(RateControlModule, StaleGyroPublishesInvalidTorqueAndNotifiesCommanderHandoff)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(300000U);
    WorkQueue queue{queue_mutex};
    HostIsrCriticalSection timing_critical;

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> allocation_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> land_topic{
        shahbaz::msg::TopicId::VehicleLandDetected, topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> control_mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleTorqueSetpoint> torque_topic{
        shahbaz::msg::TopicId::VehicleTorqueSetpoint, topic_data_mutex, topic_callback_mutex};

    RateControlModule::RuntimeConfig config{};
    config.control.maximum_imu_age_us = 10000U;
    config.control.maximum_setpoint_age_us = 10000U;
    config.control.maximum_allocator_age_us = 10000U;
    config.control.maximum_land_age_us = 10000U;
    config.update_interval_us = 4000U;
    FaultRecorder fault{};

    RateControlModule module{
        queue, &fake_now, &clock,
        imu_topic, setpoint_topic, allocation_topic, land_topic,
        armed_topic, control_mode_topic, torque_topic,
        config, timing_critical, &record_fault, &fault};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    publish_inputs(imu_topic, setpoint_topic, allocation_topic, land_topic,
                   armed_topic, control_mode_topic, clock.now());
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.last_update_valid());

    // No new input: periodic expiry detects the gyro timeout without reusing torque.
    clock.advance_us(20000U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_TRUE(module.control_failure());
    EXPECT_FALSE(module.last_update_valid());
    ASSERT_EQ(fault.calls, 1U);
    EXPECT_TRUE(fault.failed);
    EXPECT_EQ(fault.timestamp_us, clock.now());

    VehicleTorqueSetpoint torque{};
    std::uint64_t generation = 0U;
    ASSERT_EQ(torque_topic.copy(torque, generation),
              shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_FALSE(torque.valid);
}

TEST(RateControlModule, RecoversAndClearsCommanderFaultAfterFreshInputsReturn)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    clock.advance_us(400000U);
    WorkQueue queue{queue_mutex};
    HostIsrCriticalSection timing_critical;

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> allocation_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> land_topic{
        shahbaz::msg::TopicId::VehicleLandDetected, topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> control_mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleTorqueSetpoint> torque_topic{
        shahbaz::msg::TopicId::VehicleTorqueSetpoint, topic_data_mutex, topic_callback_mutex};

    RateControlModule::RuntimeConfig config{};
    config.control.maximum_imu_age_us = 5000U;
    config.control.maximum_setpoint_age_us = 5000U;
    config.control.maximum_allocator_age_us = 5000U;
    config.control.maximum_land_age_us = 5000U;
    config.update_interval_us = 4000U;
    FaultRecorder fault{};

    RateControlModule module{
        queue, &fake_now, &clock,
        imu_topic, setpoint_topic, allocation_topic, land_topic,
        armed_topic, control_mode_topic, torque_topic,
        config, timing_critical, &record_fault, &fault};
    ASSERT_TRUE(module.ready());
    ASSERT_EQ(module.start(), WorkQueueStatus::Ok);
    ASSERT_TRUE(queue.run_one(clock.now()));

    publish_inputs(imu_topic, setpoint_topic, allocation_topic, land_topic,
                   armed_topic, control_mode_topic, clock.now());
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.last_update_valid());

    clock.advance_us(10000U);
    ASSERT_TRUE(queue.run_one(clock.now()));
    ASSERT_TRUE(module.control_failure());
    ASSERT_TRUE(fault.failed);

    publish_inputs(imu_topic, setpoint_topic, allocation_topic, land_topic,
                   armed_topic, control_mode_topic, clock.now());
    ASSERT_TRUE(queue.run_one(clock.now()));
    EXPECT_TRUE(module.last_update_valid());
    EXPECT_FALSE(module.control_failure());
    EXPECT_FALSE(fault.failed);
    EXPECT_EQ(fault.calls, 2U);
}

TEST(RateControlModule, CallbackRegistrationFailureIsReportedByReady)
{
    HostMutex topic_data_mutex;
    HostMutex topic_callback_mutex;
    HostMutex queue_mutex;
    FakeClock clock;
    WorkQueue queue{queue_mutex};
    HostIsrCriticalSection timing_critical;

    Topic<SensorCombined> imu_topic{
        shahbaz::msg::TopicId::SensorCombined, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleRatesSetpoint> setpoint_topic{
        shahbaz::msg::TopicId::VehicleRatesSetpoint, topic_data_mutex, topic_callback_mutex};
    Topic<ControlAllocatorStatus> allocation_topic{
        shahbaz::msg::TopicId::ControlAllocatorStatus, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleLandDetected> land_topic{
        shahbaz::msg::TopicId::VehicleLandDetected, topic_data_mutex, topic_callback_mutex};
    Topic<ActuatorArmed> armed_topic{
        shahbaz::msg::TopicId::ActuatorArmed, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleControlMode> control_mode_topic{
        shahbaz::msg::TopicId::VehicleControlMode, topic_data_mutex, topic_callback_mutex};
    Topic<VehicleTorqueSetpoint> torque_topic{
        shahbaz::msg::TopicId::VehicleTorqueSetpoint, topic_data_mutex, topic_callback_mutex};

    std::array<shahbaz::middleware::uorb::CallbackHandle, 8U> handles{};
    for (auto& handle : handles) {
        ASSERT_EQ(imu_topic.subscribe(&noop_topic_callback, &handle, handle),
                  shahbaz::middleware::uorb::TopicStatus::Ok);
    }

    FaultRecorder fault{};
    RateControlModule module{
        queue, &fake_now, &clock,
        imu_topic, setpoint_topic, allocation_topic, land_topic,
        armed_topic, control_mode_topic, torque_topic,
        RateControlModule::RuntimeConfig{}, timing_critical, &record_fault, &fault};
    EXPECT_FALSE(module.ready());
    EXPECT_EQ(module.start(), WorkQueueStatus::InvalidArgument);
}
