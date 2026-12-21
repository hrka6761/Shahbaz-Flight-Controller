/**
 * @file Hysteresis.hpp
 * @brief Time-delayed boolean transitions with cancellation on input bounce.
 */

#pragma once

#include <cstdint>

namespace shahbaz::system {

/** @brief Debounces a boolean state using caller-supplied monotonic microsecond timestamps. */
class Hysteresis final {
public:
    constexpr Hysteresis(const bool initial_state, const std::uint64_t delay_us) noexcept
        : state_(initial_state), delay_us_(delay_us)
    {
    }

    /** @brief Requests a state and returns the delayed current state. */
    [[nodiscard]] bool update(const bool requested_state, const std::uint64_t now_us) noexcept
    {
        return set_hysteresis_time_from(requested_state, now_us);
    }

    /** @brief PX4-style transition request; a request reversal restarts the delay. */
    [[nodiscard]] bool set_hysteresis_time_from(
        const bool requested_state,
        const std::uint64_t now_us) noexcept
    {
        if (requested_state == state_) {
            pending_ = false;
            return state_;
        }
        if (!pending_ || pending_state_ != requested_state) {
            pending_ = true;
            pending_state_ = requested_state;
            pending_since_us_ = now_us;
        }
        if (delay_us_ == 0U || (now_us >= pending_since_us_ && now_us - pending_since_us_ >= delay_us_)) {
            state_ = pending_state_;
            pending_ = false;
        }
        return state_;
    }

    void set_delay_us(const std::uint64_t delay_us) noexcept { delay_us_ = delay_us; }
    void reset(const bool state) noexcept
    {
        state_ = state;
        pending_ = false;
        pending_state_ = state;
        pending_since_us_ = 0U;
    }

    [[nodiscard]] bool state() const noexcept { return state_; }
    [[nodiscard]] bool pending() const noexcept { return pending_; }
    [[nodiscard]] std::uint64_t delay_us() const noexcept { return delay_us_; }

private:
    bool state_;
    std::uint64_t delay_us_;
    bool pending_{false};
    bool pending_state_{false};
    std::uint64_t pending_since_us_{0U};
};

} // namespace shahbaz::system
