/**
 * @file LandDetector.hpp
 * @brief Time-hysteresis ground-contact, landed and freefall classification.
 */
#pragma once

#include <cmath>
#include <cstdint>

#include "messages.hpp"

namespace shahbaz::modules::land_detector {

struct Config final {
    float max_abs_vz{0.15F};
    float max_thrust_contact{0.10F};
    float max_thrust_landed{0.05F};
    float max_rate{0.08F};
    float near_ground_m{0.25F};
    float freefall_accel_m_s2{1.0F};

    std::uint64_t contact_us{100000U};
    std::uint64_t maybe_landed_us{500000U};
    std::uint64_t landed_us{1000000U};
    std::uint64_t freefall_us{100000U};
    std::uint64_t contact_without_tof_us{500000U};
    std::uint64_t max_age_us{250000U};

    [[nodiscard]] bool valid() const noexcept
    {
        return std::isfinite(max_abs_vz) && max_abs_vz > 0.0F &&
               std::isfinite(max_thrust_contact) && max_thrust_contact > 0.0F &&
               max_thrust_contact <= 1.0F &&
               std::isfinite(max_thrust_landed) && max_thrust_landed >= 0.0F &&
               max_thrust_landed <= max_thrust_contact &&
               std::isfinite(max_rate) && max_rate > 0.0F &&
               std::isfinite(near_ground_m) && near_ground_m > 0.0F &&
               std::isfinite(freefall_accel_m_s2) &&
               freefall_accel_m_s2 > 0.0F &&
               contact_us > 0U && maybe_landed_us > 0U && landed_us > 0U &&
               freefall_us > 0U && contact_without_tof_us >= contact_us &&
               max_age_us > 0U;
    }
};

/**
 * @brief One coherent detection epoch.
 *
 * Thrust is the allocator's normalized achieved_thrust proxy in [0,1] (the
 * mean post-slew motor command), not a physical force measurement. Angular
 * rate and acceleration are Euclidean norms in rad/s and m/s^2. HAGL is
 * positive up. timestamp_sample identifies the newest contributing sample;
 * the module independently validates each source's age and skew.
 */
struct Input final {
    std::uint64_t timestamp_sample{0U};
    float vz_m_s{msg::kInvalidFloat};
    float thrust{msg::kInvalidFloat};
    float rate_norm{msg::kInvalidFloat};
    float accel_norm{msg::kInvalidFloat};
    float hagl_m{msg::kInvalidFloat};
    bool valid{false};
    bool tof_valid{false};
};

/** @brief A time-qualified boolean condition with no timestamp-zero sentinel. */
class TimedHysteresis final {
public:
    [[nodiscard]] bool update(
        const bool condition,
        const std::uint64_t now_us,
        const std::uint64_t dwell_us) noexcept
    {
        if (!condition) {
            reset();
            return false;
        }
        if (!active_) {
            active_ = true;
            since_us_ = now_us;
        }
        if (now_us < since_us_) {
            since_us_ = now_us;
            return dwell_us == 0U;
        }
        return now_us - since_us_ >= dwell_us;
    }

    void reset() noexcept
    {
        active_ = false;
        since_us_ = 0U;
    }

    [[nodiscard]] bool active() const noexcept { return active_; }

private:
    std::uint64_t since_us_{0U};
    bool active_{false};
};

/**
 * @brief Detects ground contact, possible landing, full landing and freefall.
 *
 * Landing is informational only. This class never disarms or changes actuator
 * output. Commander must apply its own flight-mode and safety policy before
 * deciding to disarm.
 */
class MulticopterLandDetector final {
public:
    explicit MulticopterLandDetector(const Config config = {}) noexcept
        : config_(config)
    {
    }

    [[nodiscard]] bool valid_config() const noexcept { return config_.valid(); }

    [[nodiscard]] msg::VehicleLandDetected update(
        const Input& input,
        const std::uint64_t now_us) noexcept
    {
        msg::VehicleLandDetected output{};
        output.timestamp = now_us;
        output.timestamp_sample = input.timestamp_sample;

        const bool numeric_input_valid =
            std::isfinite(input.vz_m_s) &&
            std::isfinite(input.thrust) && input.thrust >= 0.0F &&
            input.thrust <= 1.0F &&
            std::isfinite(input.rate_norm) && input.rate_norm >= 0.0F &&
            std::isfinite(input.accel_norm) && input.accel_norm >= 0.0F;
        const bool tof_input_valid = !input.tof_valid ||
            (std::isfinite(input.hagl_m) && input.hagl_m >= 0.0F);

        if (!config_.valid() || !input.valid || !numeric_input_valid ||
            !tof_input_valid || now_us < input.timestamp_sample ||
            now_us - input.timestamp_sample > config_.max_age_us ||
            (have_last_update_ && now_us < last_update_us_) ||
            (have_last_sample_ &&
             input.timestamp_sample < last_sample_us_)) {
            reset();
            return output;
        }

        // An unchanged sensor epoch must not advance any hysteresis timer.
        // The cached state remains usable only while the source epoch is fresh.
        if (have_last_sample_ && input.timestamp_sample == last_sample_us_) {
            output = last_output_;
            output.timestamp = now_us;
            return output;
        }

        const bool tof_mode_changed =
            have_last_sample_ && input.tof_valid != last_tof_valid_;
        if (tof_mode_changed) {
            // Losing or recovering ToF changes the contact evidence. Restart
            // contact confirmation; do not inherit a shorter ToF dwell time.
            contact_hysteresis_.reset();
        }

        // Freefall is detected independently, but a confirmed ballistic
        // interval must never be reclassified as ground contact (notably
        // around the zero-vertical-speed point of an arc when ToF is absent).
        const bool freefall_condition =
            input.accel_norm < config_.freefall_accel_m_s2;
        output.freefall = freefall_hysteresis_.update(
            freefall_condition, now_us, config_.freefall_us);

        const bool near_ground = !input.tof_valid ||
                                 input.hagl_m <= config_.near_ground_m;
        const bool contact_condition =
            !output.freefall &&
            std::fabs(input.vz_m_s) < config_.max_abs_vz &&
            input.thrust < config_.max_thrust_contact &&
            near_ground;

        output.ground_contact = contact_hysteresis_.update(
            contact_condition,
            now_us,
            input.tof_valid ? config_.contact_us
                            : config_.contact_without_tof_us);

        const bool maybe_landed_condition =
            output.ground_contact &&
            input.rate_norm < config_.max_rate &&
            input.thrust <= config_.max_thrust_landed;
        output.maybe_landed = maybe_landed_hysteresis_.update(
            maybe_landed_condition, now_us, config_.maybe_landed_us);

        // This timer starts only after maybe_landed has itself passed its
        // dwell interval. A brief rotation/thrust/vertical-speed disturbance
        // resets the chain instead of preserving partial landing time.
        output.landed = landed_hysteresis_.update(
            output.maybe_landed, now_us, config_.landed_us);

        output.valid = true;
        last_sample_us_ = input.timestamp_sample;
        last_update_us_ = now_us;
        last_tof_valid_ = input.tof_valid;
        last_output_ = output;
        have_last_sample_ = true;
        have_last_update_ = true;
        return output;
    }

    void reset() noexcept
    {
        contact_hysteresis_.reset();
        maybe_landed_hysteresis_.reset();
        landed_hysteresis_.reset();
        freefall_hysteresis_.reset();
        last_sample_us_ = 0U;
        last_update_us_ = 0U;
        last_tof_valid_ = false;
        have_last_sample_ = false;
        have_last_update_ = false;
        last_output_ = msg::VehicleLandDetected{};
    }

private:
    Config config_{};
    TimedHysteresis contact_hysteresis_{};
    TimedHysteresis maybe_landed_hysteresis_{};
    TimedHysteresis landed_hysteresis_{};
    TimedHysteresis freefall_hysteresis_{};
    msg::VehicleLandDetected last_output_{};
    std::uint64_t last_sample_us_{0U};
    std::uint64_t last_update_us_{0U};
    bool have_last_sample_{false};
    bool have_last_update_{false};
    bool last_tof_valid_{false};
};

} // namespace shahbaz::modules::land_detector
