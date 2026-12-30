/**
 * @file messages.hpp
 * @brief Fixed-layout, fail-safe-by-default message contracts for Shahbaz uORB topics.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace shahbaz::msg {

inline constexpr float kInvalidFloat = std::numeric_limits<float>::quiet_NaN();

/** @brief Stable topic identifiers; values are wire-independent registry keys. */
enum class TopicId : std::uint16_t {
    SensorAccel = 1U,
    SensorGyro = 2U,
    SensorBaro = 3U,
    DistanceSensor = 4U,
    SensorHygrometer = 5U,
    SensorCombined = 6U,
    VehicleAirData = 7U,
    VehicleAttitude = 8U,
    VehicleLocalPosition = 9U,
    VehicleLandDetected = 10U,
    ManualControlInput = 11U,
    ManualControlSetpoint = 12U,
    TrajectorySetpoint = 13U,
    VehicleAttitudeSetpoint = 14U,
    VehicleRatesSetpoint = 15U,
    VehicleTorqueSetpoint = 16U,
    VehicleThrustSetpoint = 17U,
    ActuatorMotors = 18U,
    ControlAllocatorStatus = 19U,
    ActuatorArmed = 20U,
    VehicleCommand = 21U,
    VehicleStatus = 22U,
    VehicleControlMode = 23U,
    FailsafeFlags = 24U,
    LinkStatus = 25U,
    LedControl = 26U,
    ParameterUpdate = 27U,
    ActuatorOutputStatus = 28U,
};

enum class SignalQuality : std::uint8_t { Unknown, Good, Weak, Critical };
enum class ArmingState : std::uint8_t { Disarmed, Armed };
enum class NavState : std::uint8_t { Manual, AltitudeHold, CommsLostHold, Landing };
enum class VehicleCommandId : std::uint16_t { Arm = 1U, Disarm = 2U, Takeoff = 3U, Land = 4U, TakeoverControl = 5U };
enum class ControlLimitReason : std::uint8_t { None, RollPitchPriority, YawLimit, ThrustLimit, MotorLimit, InvalidInput };

/** @brief Raw accelerometer sample; acceleration is m/s^2 in body FRD coordinates. */
struct SensorAccel final {
    std::uint64_t timestamp{0U};                 ///< Publish time, monotonic microseconds.
    std::uint64_t timestamp_sample{0U};          ///< Sensor sample time, monotonic microseconds.
    float xyz_m_s2[3U]{kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< FRD acceleration, m/s^2.
    bool valid{false}; ///< False until the payload has been validated.
    bool clipping{false}; ///< True if any raw accelerometer axis reached INT16_MIN or INT16_MAX.
};

/** @brief Raw gyroscope sample; angular rate is rad/s in body FRD coordinates. */
struct SensorGyro final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float xyz_rad_s[3U]{kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< FRD angular rate, rad/s.
    bool valid{false}; ///< False until the payload has been validated.
    bool clipping{false}; ///< True if any raw gyroscope axis reached INT16_MIN or INT16_MAX.
};

/** @brief Barometer measurement and relative altitude estimate. */
struct SensorBaro final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float pressure_pa{kInvalidFloat}; ///< Absolute pressure, Pa.
    float temperature_c{kInvalidFloat}; ///< Sensor temperature, °C.
    float altitude_rel_m{kInvalidFloat}; ///< Relative altitude, m; positive upward.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Downward range measurement; distances are meters and quality is 0..100. */
struct DistanceSensor final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float current_distance_m{kInvalidFloat}; ///< Measured range, m.
    float min_distance_m{kInvalidFloat}; ///< Configured valid lower range, m.
    float max_distance_m{kInvalidFloat}; ///< Configured valid upper range, m.
    std::uint8_t signal_quality{0U}; ///< Estimated return-signal quality in [0,100].
    std::uint8_t range_status{0xFFU}; ///< ST VL53L0X API RangeStatus; 0 means valid, 0xFF means unavailable.
    bool valid{false}; ///< False until status, quality, range and freshness have been validated.
};

/** @brief Ambient temperature and relative humidity measurement. */
struct SensorHygrometer final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float temperature_c{kInvalidFloat}; ///< Ambient temperature, °C.
    float humidity_rh{kInvalidFloat}; ///< Relative humidity, percent in [0,100].
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Calibrated gyro/accelerometer values and accumulated sample durations. */
struct SensorCombined final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float gyro_rad[3U]{kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< FRD angular rate, rad/s.
    float accel_m_s2[3U]{kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< FRD acceleration, m/s^2.
    float gyro_integral_dt_s{kInvalidFloat}; ///< Duration represented by gyro integral, s.
    float accel_integral_dt_s{kInvalidFloat}; ///< Duration represented by acceleration integral, s.
    std::uint8_t valid_flags{0U}; ///< Bit 0 gyro valid, bit 1 accelerometer valid.
    bool valid{false}; ///< False until the payload has been validated.
    // Appended fields preserve offsets of the original message members.
    float delta_angle_rad[3U]{kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< Integrated body-FRD angular increment, rad.
    float delta_velocity_m_s[3U]{kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< Integrated body-FRD specific-force increment, m/s.
};

/** @brief Air data from barometer; altitude is relative to takeoff reference. */
struct VehicleAirData final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float baro_alt_rel_m{kInvalidFloat}; ///< Relative altitude, m; positive upward.
    float pressure_pa{kInvalidFloat}; ///< Absolute pressure, Pa.
    float temperature_c{kInvalidFloat}; ///< Barometer temperature, °C.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Estimated attitude quaternion, scalar first, mapping body FRD to local NED. */
struct VehicleAttitude final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float q[4U]{kInvalidFloat, kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< (w,x,y,z), unitless.
    float delta_q_reset[4U]{1.0F, 0.0F, 0.0F, 0.0F}; ///< Reset delta quaternion identity.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Local vertical state; NED z/vz/az are Down-positive while HAGL is positive up. */
struct VehicleLocalPosition final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float z_m{kInvalidFloat}; ///< Local NED vertical position, m, Down-positive.
    float vz_m_s{kInvalidFloat}; ///< Local NED vertical velocity, m/s, Down-positive.
    float az_m_s2{kInvalidFloat}; ///< Local NED vertical acceleration, m/s^2, Down-positive.
    float hagl_m{kInvalidFloat}; ///< Height above ground, m, positive upward; separate from z.
    float takeoff_alt_ref_m{kInvalidFloat}; ///< Takeoff reference altitude, m.
    float z_uncertainty_m{kInvalidFloat}; ///< One-sigma NED z uncertainty, m.
    float vz_uncertainty_m_s{kInvalidFloat}; ///< One-sigma vertical speed uncertainty, m/s.
    float hagl_uncertainty_m{kInvalidFloat}; ///< One-sigma height-above-ground uncertainty, m.
    std::uint8_t quality{0U}; ///< Estimator quality in [0,100], zero means unavailable.
    bool z_valid{false}; ///< z_m is valid.
    bool vz_valid{false}; ///< vz_m_s and az_m_s2 are valid.
    bool hagl_valid{false}; ///< hagl_m is valid.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Ground-contact and landing classifier outputs. */
struct VehicleLandDetected final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    bool ground_contact{false}; ///< Contact is currently detected.
    bool maybe_landed{false}; ///< Landing is plausible but not confirmed.
    bool landed{false}; ///< Stable complete landing is confirmed.
    bool freefall{false}; ///< Downward acceleration indicates freefall.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Authenticated manual input; axes are normalized and throttle is [0,1]. */
struct ManualControlInput final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float roll{kInvalidFloat}; ///< Normalized [-1,1], unitless.
    float pitch{kInvalidFloat}; ///< Normalized [-1,1], unitless.
    float yaw{kInvalidFloat}; ///< Normalized [-1,1], unitless.
    float throttle{kInvalidFloat}; ///< Normalized [0,1], unitless.
    std::uint32_t seq{0U}; ///< Monotonic client sequence number.
    std::uint32_t client_id{0U}; ///< Authenticated active client identifier.
    bool takeover_requested{false}; ///< Explicit operator request to reclaim control.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Validated manual input after link freshness and bounds checks. */
struct ManualControlSetpoint final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float roll{kInvalidFloat}; ///< Normalized [-1,1], unitless.
    float pitch{kInvalidFloat}; ///< Normalized [-1,1], unitless.
    float yaw{kInvalidFloat}; ///< Normalized [-1,1], unitless.
    float throttle{kInvalidFloat}; ///< Normalized [0,1], unitless.
    std::uint32_t seq{0U}; ///< Accepted source sequence number.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Local NED trajectory request; z and vz are Down-positive. */
struct TrajectorySetpoint final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float z_m{kInvalidFloat}; ///< Local NED z target, m, Down-positive.
    float vz_m_s{kInvalidFloat}; ///< Local NED vertical speed target, m/s, Down-positive.
    float yaw_rad{kInvalidFloat}; ///< Relative yaw target, rad.
    float yawspeed_rad_s{kInvalidFloat}; ///< Yaw rate target, rad/s.
    float tilt_x_rad{kInvalidFloat}; ///< Body tilt target, rad.
    float tilt_y_rad{kInvalidFloat}; ///< Body tilt target, rad.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Desired attitude and yaw rate. */
struct VehicleAttitudeSetpoint final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float q_d[4U]{kInvalidFloat, kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< Desired (w,x,y,z), unitless.
    float yaw_sp_move_rate_rad_s{kInvalidFloat}; ///< Desired yaw slew rate, rad/s.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Desired body angular velocity, rad/s. */
struct VehicleRatesSetpoint final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float roll_rad_s{kInvalidFloat}; ///< Body x angular rate, rad/s.
    float pitch_rad_s{kInvalidFloat}; ///< Body y angular rate, rad/s.
    float yaw_rad_s{kInvalidFloat}; ///< Body z angular rate, rad/s.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Normalized body torque request; dimensionless until actuator calibration is defined. */
struct VehicleTorqueSetpoint final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float xyz[3U]{kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< Normalized body torque request, unitless.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Normalized thrust request; reverse thrust is unsupported in v1. */
struct VehicleThrustSetpoint final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float xyz[3U]{kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< Normalized thrust request, unitless.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Four normalized motor commands in [0,1], never reverse in v1. */
struct ActuatorMotors final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    float control[4U]{kInvalidFloat, kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< Motor commands [0,1].
    std::uint32_t sequence{0U}; ///< Monotonic actuator command sequence.
    std::uint8_t valid_mask{0U}; ///< Bit i marks motor channel i valid.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Allocator saturation report; flags identify roll, pitch, yaw or thrust limiting. */
struct ControlAllocatorStatus final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    std::uint8_t saturation_flags{0U}; ///< Bit 0 roll, bit 1 pitch, bit 2 yaw, bit 3 thrust.
    ControlLimitReason limiting_reason{ControlLimitReason::None}; ///< Primary allocator limit cause.
    float limiting_scale{kInvalidFloat}; ///< Fraction of requested control retained in [0,1].
    float achieved_thrust{kInvalidFloat}; ///< Normalized [0,1].
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Reason why the actuator output gate rejected or failed an output update. */
enum class ActuatorOutputFault : std::uint8_t {
    None,
    InvalidCommand,
    StaleCommand,
    HardwareFailure
};

/** @brief Observable actuator-output fault sent to Commander. */
struct ActuatorOutputStatus final {
    std::uint64_t timestamp{0U};
    std::uint64_t timestamp_sample{0U};
    ActuatorOutputFault fault{ActuatorOutputFault::None};
    std::uint32_t error_count{0U};
    std::uint8_t channel{0xFFU}; ///< 0..3 identifies a channel; 0xFF means all/unknown.
    bool valid{false};
};

/** @brief Actuator safety state; all outputs default to disarmed and unlocked. */
struct ActuatorArmed final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    bool armed{false}; ///< Motor output may be enabled only when true and all gates pass.
    bool prearmed{false}; ///< Pre-arm state; does not authorize thrust.
    bool force_failsafe{false}; ///< Force failsafe behavior.
    bool lockdown{false}; ///< Force actuator outputs to safe state.
    bool manual_lockdown{false}; ///< Operator-requested output lockdown.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Command envelope; command-specific float parameters are invalid until valid is true. */
struct VehicleCommand final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    VehicleCommandId command{VehicleCommandId::Disarm}; ///< Safe default command; ignored unless valid.
    float param[7U]{kInvalidFloat, kInvalidFloat, kInvalidFloat, kInvalidFloat,
                    kInvalidFloat, kInvalidFloat, kInvalidFloat}; ///< Units and meaning are command-specific.
    std::uint32_t source_client_id{0U}; ///< Authenticated command source.
    std::uint32_t sequence{0U}; ///< Command sequence for replay/staleness checks.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief High-level arming and navigation state for telemetry and consumers. */
struct VehicleStatus final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    ArmingState arming_state{ArmingState::Disarmed}; ///< Current arm state.
    NavState nav_state{NavState::Manual}; ///< Current control mode.
    std::uint32_t flight_time_ms{0U}; ///< Flight duration, milliseconds.
    bool failsafe{false}; ///< True when Commander has entered a failsafe response.
    bool pre_flight_checks_pass{false}; ///< True only after all configured arm checks pass.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Enabled control loops; all remain disabled until explicitly published valid. */
struct VehicleControlMode final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    bool manual_enabled{false}; ///< Manual pilot input is accepted.
    bool attitude_enabled{false}; ///< Attitude stabilization is enabled.
    bool rates_enabled{false}; ///< Body rate control is enabled.
    bool altitude_enabled{false}; ///< Vertical altitude hold is enabled.
    bool auto_takeoff_enabled{false}; ///< Explicit auto-takeoff sequence is active.
    bool auto_land_enabled{false}; ///< Explicit auto-land sequence is active.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Explicit safety-health flags consumed by Commander pre-arm checks. */
enum class FailsafeReason : std::uint8_t {
    None,
    CommunicationsLoss,
    BarometerFailure,
    TofFailure,
    ImuFailure,
    BarometerAndTofFailure
};

struct FailsafeFlags final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    bool sensor_failure{false}; ///< Required sensor data is invalid or stale.
    bool estimator_failure{false}; ///< Required estimate is invalid or stale.
    bool link_lost{false}; ///< Valid heartbeat timeout exceeded.
    bool control_failure{false}; ///< Control/actuator path has failed.
    bool valid{false}; ///< False until the payload has been validated.
    // Appended fields preserve offsets of the original message members.
    FailsafeReason reason{FailsafeReason::None}; ///< Primary Commander reason.
    bool emergency_descent{false}; ///< Use the NED-down speed setpoint below.
    bool tof_final_land{false}; ///< Use the fresh ToF sample for final landing.
    float vertical_speed_setpoint_m_s{kInvalidFloat}; ///< NED-down; positive is descent.
    float tof_distance_m{kInvalidFloat}; ///< Fresh accepted range, metres.
};

/** @brief Authenticated link heartbeat and signal status. */
struct LinkStatus final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    std::int8_t rssi_dbm{0}; ///< Received signal strength, dBm; meaningful when valid.
    SignalQuality signal_quality{SignalQuality::Unknown}; ///< Good/weak/critical classification from RSSI policy.
    std::uint32_t active_client_id{0U}; ///< Authenticated controller identifier.
    std::uint32_t comms_lost_ms{0U}; ///< Time since valid heartbeat, milliseconds.
    bool connected{false}; ///< Application link is authenticated and active.
    bool heartbeat_valid{false}; ///< Most recent heartbeat passed validation.
    bool awaiting_takeover{false}; ///< Reconnection requires explicit user takeover.
    bool valid{false}; ///< False until the payload has been validated.
    std::uint64_t rssi_timestamp_sample{0U}; ///< Monotonic time of the latest measured RSSI, microseconds.
    // Appended field: increments for each newly granted control lease.
    std::uint32_t control_lease_generation{0U};
};

/** @brief Physical status LED request; red blinking denotes invalid/lost link. */
struct LedControl final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    bool green_on{false}; ///< Solid green denotes a valid active link.
    bool red_blink{false}; ///< Blinking red denotes a lost/invalid link.
    bool valid{false}; ///< False until the payload has been validated.
};

/** @brief Monotonic parameter generation notification; persistence is handled elsewhere. */
struct ParameterUpdate final {
    std::uint64_t timestamp{0U}; ///< Monotonic publish time, microseconds.
    std::uint64_t timestamp_sample{0U}; ///< Monotonic originating sample time, microseconds.
    std::uint32_t generation{0U}; ///< Monotonic parameter-set generation.
    bool valid{false}; ///< False until the payload has been validated.
};

template <typename Message>
struct TopicTraits;

#define SHAHBAZ_TOPIC_TRAIT(MessageType, Topic) \
    template <> struct TopicTraits<MessageType> final { \
        static constexpr TopicId id = TopicId::Topic; \
    }

SHAHBAZ_TOPIC_TRAIT(SensorAccel, SensorAccel);
SHAHBAZ_TOPIC_TRAIT(SensorGyro, SensorGyro);
SHAHBAZ_TOPIC_TRAIT(SensorBaro, SensorBaro);
SHAHBAZ_TOPIC_TRAIT(DistanceSensor, DistanceSensor);
SHAHBAZ_TOPIC_TRAIT(SensorHygrometer, SensorHygrometer);
SHAHBAZ_TOPIC_TRAIT(SensorCombined, SensorCombined);
SHAHBAZ_TOPIC_TRAIT(VehicleAirData, VehicleAirData);
SHAHBAZ_TOPIC_TRAIT(VehicleAttitude, VehicleAttitude);
SHAHBAZ_TOPIC_TRAIT(VehicleLocalPosition, VehicleLocalPosition);
SHAHBAZ_TOPIC_TRAIT(VehicleLandDetected, VehicleLandDetected);
SHAHBAZ_TOPIC_TRAIT(ManualControlInput, ManualControlInput);
SHAHBAZ_TOPIC_TRAIT(ManualControlSetpoint, ManualControlSetpoint);
SHAHBAZ_TOPIC_TRAIT(TrajectorySetpoint, TrajectorySetpoint);
SHAHBAZ_TOPIC_TRAIT(VehicleAttitudeSetpoint, VehicleAttitudeSetpoint);
SHAHBAZ_TOPIC_TRAIT(VehicleRatesSetpoint, VehicleRatesSetpoint);
SHAHBAZ_TOPIC_TRAIT(VehicleTorqueSetpoint, VehicleTorqueSetpoint);
SHAHBAZ_TOPIC_TRAIT(VehicleThrustSetpoint, VehicleThrustSetpoint);
SHAHBAZ_TOPIC_TRAIT(ActuatorMotors, ActuatorMotors);
SHAHBAZ_TOPIC_TRAIT(ControlAllocatorStatus, ControlAllocatorStatus);
SHAHBAZ_TOPIC_TRAIT(ActuatorArmed, ActuatorArmed);
SHAHBAZ_TOPIC_TRAIT(VehicleCommand, VehicleCommand);
SHAHBAZ_TOPIC_TRAIT(VehicleStatus, VehicleStatus);
SHAHBAZ_TOPIC_TRAIT(VehicleControlMode, VehicleControlMode);
SHAHBAZ_TOPIC_TRAIT(FailsafeFlags, FailsafeFlags);
SHAHBAZ_TOPIC_TRAIT(LinkStatus, LinkStatus);
SHAHBAZ_TOPIC_TRAIT(LedControl, LedControl);
SHAHBAZ_TOPIC_TRAIT(ParameterUpdate, ParameterUpdate);

#undef SHAHBAZ_TOPIC_TRAIT

template <typename Message>
[[nodiscard]] constexpr TopicId topic_id_of() noexcept
{
    return TopicTraits<Message>::id;
}

inline constexpr std::array<TopicId, 27U> kTopicIds{{
    TopicId::SensorAccel, TopicId::SensorGyro, TopicId::SensorBaro, TopicId::DistanceSensor,
    TopicId::SensorHygrometer, TopicId::SensorCombined, TopicId::VehicleAirData, TopicId::VehicleAttitude,
    TopicId::VehicleLocalPosition, TopicId::VehicleLandDetected, TopicId::ManualControlInput,
    TopicId::ManualControlSetpoint, TopicId::TrajectorySetpoint, TopicId::VehicleAttitudeSetpoint,
    TopicId::VehicleRatesSetpoint, TopicId::VehicleTorqueSetpoint, TopicId::VehicleThrustSetpoint,
    TopicId::ActuatorMotors, TopicId::ControlAllocatorStatus, TopicId::ActuatorArmed, TopicId::VehicleCommand,
    TopicId::VehicleStatus, TopicId::VehicleControlMode, TopicId::FailsafeFlags, TopicId::LinkStatus,
    TopicId::LedControl, TopicId::ParameterUpdate,
}};

/** @brief Compile-time registry check used by Host tests and static assertions. */
[[nodiscard]] constexpr bool topic_ids_are_unique() noexcept
{
    for (std::size_t i = 0U; i < kTopicIds.size(); ++i) {
        for (std::size_t j = i + 1U; j < kTopicIds.size(); ++j) {
            if (kTopicIds[i] == kTopicIds[j]) {
                return false;
            }
        }
    }
    return true;
}

static_assert(topic_ids_are_unique(), "uORB TopicId values must be unique");
static_assert(std::is_trivially_copyable<SensorAccel>::value, "Messages must remain trivially copyable");

} // namespace shahbaz::msg
