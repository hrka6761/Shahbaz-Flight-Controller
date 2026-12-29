/**
 * @file TakeoffHandling.hpp
 * @brief Monotonic spoolup, ready, takeoff-ramp and flight state machine.
 */
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace shahbaz::modules::mc_pos_control {

enum class TakeoffState : std::uint8_t {
    Disarmed, Spoolup, ReadyForTakeoff, Rampup, Flight
};

struct TakeoffConfig final {
    std::uint64_t spoolup_us{500000U};
    std::uint64_t rampup_us{1000000U};
    [[nodiscard]] bool valid() const noexcept
    {
        return spoolup_us > 0U && rampup_us > 0U;
    }
};

class TakeoffHandling final {
public:
    explicit TakeoffHandling(const TakeoffConfig& config = {}) noexcept
        : config_(config), valid_config_(config.valid())
    {
    }
    TakeoffHandling(const std::uint64_t spoolup_us,
                    const std::uint64_t rampup_us) noexcept
        : TakeoffHandling(TakeoffConfig{spoolup_us, rampup_us})
    {
    }

    [[nodiscard]] bool valid_config() const noexcept { return valid_config_; }
    [[nodiscard]] TakeoffState state() const noexcept { return state_; }

    [[nodiscard]] TakeoffState update(
        const bool armed,
        const bool request,
        const bool ground_contact,
        const std::uint64_t now_us) noexcept
    {
        if (!valid_config_ || !armed) {
            reset();
            return state_;
        }
        if (have_last_update_ && now_us < last_update_us_) {
            reset();
            state_ = TakeoffState::Spoolup;
            state_since_us_ = now_us;
            last_update_us_ = now_us;
            have_last_update_ = true;
            return state_;
        }
        last_update_us_ = now_us;
        have_last_update_ = true;

        switch (state_) {
        case TakeoffState::Disarmed:
            state_ = TakeoffState::Spoolup;
            state_since_us_ = now_us;
            break;
        case TakeoffState::Spoolup:
            if (now_us - state_since_us_ >= config_.spoolup_us) {
                state_ = TakeoffState::ReadyForTakeoff;
                state_since_us_ = now_us;
            }
            break;
        case TakeoffState::ReadyForTakeoff:
            if (request && ground_contact) {
                state_ = TakeoffState::Rampup;
                state_since_us_ = now_us;
            }
            break;
        case TakeoffState::Rampup:
            if (now_us - state_since_us_ >= config_.rampup_us) {
                state_ = TakeoffState::Flight;
                state_since_us_ = now_us;
            }
            break;
        case TakeoffState::Flight:
            // Landing/disarm policy belongs to Commander.
            break;
        }
        return state_;
    }

    [[nodiscard]] float ramp_fraction(const std::uint64_t now_us) const noexcept
    {
        switch (state_) {
        case TakeoffState::Disarmed:
        case TakeoffState::Spoolup:
        case TakeoffState::ReadyForTakeoff:
            return 0.0F;
        case TakeoffState::Rampup: {
            if (now_us < state_since_us_) {
                return 0.0F;
            }
            const float p = std::clamp(
                static_cast<float>(now_us - state_since_us_) /
                    static_cast<float>(config_.rampup_us),
                0.0F, 1.0F);
            return p * p * (3.0F - 2.0F * p);
        }
        case TakeoffState::Flight:
            return 1.0F;
        }
        return 0.0F;
    }

    [[nodiscard]] float ramp(
        const float thrust, const std::uint64_t now_us) const noexcept
    {
        return std::isfinite(thrust) && thrust >= 0.0F
            ? thrust * ramp_fraction(now_us) : 0.0F;
    }

    void reset() noexcept
    {
        state_ = TakeoffState::Disarmed;
        state_since_us_ = 0U;
        last_update_us_ = 0U;
        have_last_update_ = false;
    }

private:
    TakeoffConfig config_{};
    std::uint64_t state_since_us_{0U};
    std::uint64_t last_update_us_{0U};
    TakeoffState state_{TakeoffState::Disarmed};
    bool valid_config_{false};
    bool have_last_update_{false};
};

} // namespace shahbaz::modules::mc_pos_control
