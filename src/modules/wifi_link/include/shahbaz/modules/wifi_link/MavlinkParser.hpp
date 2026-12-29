/**
 * @file MavlinkParser.hpp
 * @brief Bounded MAVLink 2/common parser for one authenticated DTLS peer.
 *
 * The generated MAVLink library owns packet framing and CRC validation.
 * Transport authentication/confidentiality is provided by DTLS before bytes
 * are passed to this parser.
 */
#pragma once

#include <cstddef>
#include <cstdint>

#include "common/mavlink.h"

namespace shahbaz::modules::wifi_link {

struct MavlinkParseStats final {
    std::uint32_t accepted_frames{0};
    std::uint32_t parse_errors{0};
    std::uint32_t mavlink1_frames{0};
    std::uint32_t signed_frames{0};
    std::uint32_t unsupported_incompat_flags{0};
    std::uint32_t invalid_source_ids{0};
};

/**
 * @brief Incremental MAVLink parser with state isolated per peer/session.
 *
 * Feed only plaintext obtained from a successfully authenticated DTLS peer.
 * The callback runs synchronously and must not retain the message reference.
 */
class MavlinkParser final {
public:
    using MessageHandler = void (*)(void* context, const mavlink_message_t& message) noexcept;

    /**
     * @brief Parse one or more MAVLink frames from a datagram payload.
     * @return Number of accepted MAVLink 2/common frames delivered to handler.
     */
    [[nodiscard]] std::size_t feed(
        const std::uint8_t* data,
        std::size_t length,
        MessageHandler handler,
        void* context) noexcept {
        if (data == nullptr || length == 0U || handler == nullptr) {
            return 0U;
        }

        std::size_t accepted = 0U;
        for (std::size_t i = 0U; i < length; ++i) {
            mavlink_message_t decoded{};
            mavlink_status_t decoded_status{};
            const std::uint8_t parse_errors_before = rx_status_.parse_error;
            const auto framing = mavlink_parse_char_buffer(
                &rx_message_, &rx_status_, data[i], &decoded, &decoded_status);

            // The official convenience parser deliberately converts BAD_CRC
            // and BAD_SIGNATURE into INCOMPLETE (0) after resetting its state.
            // Observe its documented parse_error counter rather than assuming
            // the framing return value exposes those rejected frames.
            if (framing != MAVLINK_FRAMING_OK) {
                // Incomplete bytes do not change this counter. Errors such as
                // BAD_CRC/BAD_SIGNATURE are converted to INCOMPLETE by the
                // official wrapper after incrementing parse_error. Unsigned
                // arithmetic also handles its 8-bit counter wrap.
                const std::uint8_t parse_error_delta =
                    static_cast<std::uint8_t>(rx_status_.parse_error - parse_errors_before);
                stats_.parse_errors += parse_error_delta;
                continue;
            }

            // v1 is deliberately disabled: all v1 traffic must use MAVLink 2.
            if (decoded.magic != MAVLINK_STX) {
                ++stats_.mavlink1_frames;
                continue;
            }

            // DTLS is the security boundary. Do not silently accept MAVLink
            // signing flags without configuring and verifying a second key.
            if ((decoded.incompat_flags & MAVLINK_IFLAG_SIGNED) != 0U) {
                ++stats_.signed_frames;
                continue;
            }
            if (decoded.incompat_flags != 0U) {
                ++stats_.unsupported_incompat_flags;
                continue;
            }
            if (decoded.sysid == 0U || decoded.compid == 0U) {
                ++stats_.invalid_source_ids;
                continue;
            }

            ++stats_.accepted_frames;
            ++accepted;
            handler(context, decoded);
        }
        return accepted;
    }

    [[nodiscard]] const MavlinkParseStats& stats() const noexcept {
        return stats_;
    }

    /** @brief Reset parser state after the owning DTLS session is discarded. */
    void reset() noexcept {
        rx_message_ = mavlink_message_t{};
        rx_status_ = mavlink_status_t{};
        stats_ = MavlinkParseStats{};
    }

private:
    // These are per-peer, not global mavlink_channel_t buffers. This is
    // essential when two authenticated Wi-Fi stations are connected at once.
    mavlink_message_t rx_message_{};
    mavlink_status_t rx_status_{};
    MavlinkParseStats stats_{};
};

} // namespace shahbaz::modules::wifi_link
