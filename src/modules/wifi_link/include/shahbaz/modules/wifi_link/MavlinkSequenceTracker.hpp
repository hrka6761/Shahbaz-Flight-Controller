/**
 * @file MavlinkSequenceTracker.hpp
 * @brief Extend the MAVLink 2 packet sequence byte within one peer session.
 */
#pragma once

#include <cstdint>

namespace shahbaz::modules::wifi_link {

enum class SequenceStatus : std::uint8_t {
    Accepted,
    Duplicate,
    OutOfOrder
};

struct SequenceObservation final {
    SequenceStatus status{SequenceStatus::OutOfOrder};
    std::uint32_t extended_sequence{0U};
};

/**
 * @brief Per-peer extension of MAVLink's 8-bit packet sequence.
 *
 * MAVLink 2 uses an 8-bit packet sequence for packet loss detection. Shahbaz
 * expands it to a 32-bit monotonic counter for the internal T7.2 freshness
 * contract. DTLS replay protection remains the transport's responsibility.
 */
class MavlinkSequenceTracker final {
public:
    [[nodiscard]] SequenceObservation observe(const std::uint8_t sequence) noexcept
    {
        if (!initialized_) {
            initialized_ = true;
            last_sequence_ = sequence;
            extended_sequence_ = sequence;
            return {SequenceStatus::Accepted, extended_sequence_};
        }

        const auto delta = static_cast<std::uint8_t>(sequence - last_sequence_);
        if (delta == 0U) {
            return {SequenceStatus::Duplicate, extended_sequence_};
        }

        // A modulo distance >= 128 is ambiguous/backward in an 8-bit space.
        if (delta >= 128U) {
            return {SequenceStatus::OutOfOrder, extended_sequence_};
        }

        last_sequence_ = sequence;
        extended_sequence_ += delta;
        return {SequenceStatus::Accepted, extended_sequence_};
    }

    void reset() noexcept
    {
        initialized_ = false;
        last_sequence_ = 0U;
        extended_sequence_ = 0U;
    }

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] std::uint32_t extended_sequence() const noexcept
    {
        return extended_sequence_;
    }

private:
    std::uint8_t last_sequence_{0U};
    std::uint32_t extended_sequence_{0U};
    bool initialized_{false};
};

} // namespace shahbaz::modules::wifi_link
