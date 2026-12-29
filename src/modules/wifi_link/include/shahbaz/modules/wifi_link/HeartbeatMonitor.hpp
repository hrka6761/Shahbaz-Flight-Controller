/**
 * @file HeartbeatMonitor.hpp
 * @brief Monotonic freshness monitor for an authenticated MAVLink GCS peer.
 */
#pragma once

#include <cstdint>

#include "common/mavlink.h"

namespace shahbaz::modules::wifi_link {

struct HeartbeatConfig final {
    std::uint64_t timeout_us{3000000U};

    [[nodiscard]] bool valid() const noexcept { return timeout_us > 0U; }
};

/**
 * @brief Tracks one peer. Keep one instance per DTLS peer session.
 *
 * The caller must pass only messages received from a successfully
 * authenticated DTLS session. A Wi-Fi association or DTLS handshake alone
 * does not establish a live application link.
 */
class HeartbeatMonitor final {
public:
    explicit HeartbeatMonitor(const HeartbeatConfig& config = {}) noexcept
        : config_(config), valid_config_(config_.valid()) {}

    [[nodiscard]] bool observe(
        const std::uint32_t authenticated_peer_id,
        const mavlink_message_t& message,
        const std::uint64_t received_at_us) noexcept {
        if (!valid_config_ || authenticated_peer_id == 0U ||
            message.msgid != MAVLINK_MSG_ID_HEARTBEAT ||
            message.sysid == 0U || message.compid == 0U ||
            received_at_us == 0U) {
            return false;
        }

        mavlink_heartbeat_t heartbeat{};
        mavlink_msg_heartbeat_decode(&message, &heartbeat);

        // A ground-control station identifies itself using the standard
        // MAV_TYPE_GCS / MAV_AUTOPILOT_INVALID heartbeat combination.
        if (heartbeat.type != MAV_TYPE_GCS ||
            heartbeat.autopilot != MAV_AUTOPILOT_INVALID) {
            return false;
        }

        if (seen_ && authenticated_peer_id == peer_id_) {
            // A DTLS peer is bound to the first accepted MAVLink GCS identity.
            // Changing sysid/compid must not refresh the peer's heartbeat.
            if (message.sysid != source_system_id_ ||
                message.compid != source_component_id_ ||
                received_at_us < last_heartbeat_us_) {
                return false;
            }
        }

        peer_id_ = authenticated_peer_id;
        source_system_id_ = message.sysid;
        source_component_id_ = message.compid;
        last_heartbeat_us_ = received_at_us;
        seen_ = true;
        return true;
    }

    [[nodiscard]] bool fresh(
        const std::uint32_t authenticated_peer_id,
        const std::uint64_t now_us) const noexcept {
        return valid_config_ && seen_ && authenticated_peer_id != 0U &&
               authenticated_peer_id == peer_id_ &&
               now_us >= last_heartbeat_us_ &&
               (now_us - last_heartbeat_us_) <= config_.timeout_us;
    }

    [[nodiscard]] std::uint64_t age_us(const std::uint64_t now_us) const noexcept {
        if (!seen_ || now_us < last_heartbeat_us_) {
            return UINT64_MAX;
        }
        return now_us - last_heartbeat_us_;
    }

    [[nodiscard]] std::uint64_t last_heartbeat_us() const noexcept {
        return last_heartbeat_us_;
    }

    [[nodiscard]] std::uint32_t peer_id() const noexcept { return peer_id_; }
    [[nodiscard]] std::uint8_t source_system_id() const noexcept {
        return source_system_id_;
    }
    [[nodiscard]] std::uint8_t source_component_id() const noexcept {
        return source_component_id_;
    }
    [[nodiscard]] bool seen() const noexcept { return seen_; }
    [[nodiscard]] bool valid_config() const noexcept { return valid_config_; }

    void reset() noexcept {
        peer_id_ = 0U;
        source_system_id_ = 0U;
        source_component_id_ = 0U;
        last_heartbeat_us_ = 0U;
        seen_ = false;
    }

private:
    HeartbeatConfig config_{};
    std::uint32_t peer_id_{0U};
    std::uint8_t source_system_id_{0U};
    std::uint8_t source_component_id_{0U};
    std::uint64_t last_heartbeat_us_{0U};
    bool valid_config_{false};
    bool seen_{false};
};

} // namespace shahbaz::modules::wifi_link
