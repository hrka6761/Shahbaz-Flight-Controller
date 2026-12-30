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
            // Use the upstream framing API directly so BAD_CRC and
            // BAD_SIGNATURE remain distinguishable from an incomplete frame.
            // mavlink_parse_char_buffer() intentionally converts both errors
            // to INCOMPLETE and updates/reset its transient parse counter on
            // each byte; sampling that counter per byte can falsely add 255.
            const auto framing = mavlink_frame_char_buffer(
                &rx_message_, &rx_status_, data[i], &decoded, &decoded_status);

            if (framing != MAVLINK_FRAMING_OK) {
                if (framing == MAVLINK_FRAMING_BAD_CRC) {
                    ++stats_.parse_errors;
                } else if (framing == MAVLINK_FRAMING_BAD_SIGNATURE) {
                    ++stats_.parse_errors;
                    ++stats_.signed_frames;
                } else if (framing != MAVLINK_FRAMING_INCOMPLETE) {
                    ++stats_.parse_errors;
                }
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
