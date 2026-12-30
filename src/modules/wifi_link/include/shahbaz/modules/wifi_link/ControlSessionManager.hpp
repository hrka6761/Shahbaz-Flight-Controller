/**
 * @file ControlSessionManager.hpp
 * @brief Application-level single-controller lease over authenticated peers.
 */
#pragma once

#include <cstdint>

namespace shahbaz::modules::wifi_link {

enum class ControlClaimResult : std::uint8_t {
    Granted,
    AlreadyOwner,
    Busy,
    Unauthenticated,
    HeartbeatMissing,
    InvalidPeer
};

/**
 * @brief Keeps exactly one authenticated peer as active flight controller.
 *
 * This policy is intentionally separate from DTLS transport and MAVLink source
 * IDs. Call claim() only after a valid MAV_CMD_USER_1 request from an
 * authenticated peer with a fresh HEARTBEAT. Release the lease when that
 * peer's authenticated transport session closes or its heartbeat expires.
 */
class ControlSessionManager final {
public:
    [[nodiscard]] ControlClaimResult claim(
        const std::uint32_t peer_id,
        const bool dtls_authenticated,
        const bool heartbeat_fresh) noexcept {
        if (peer_id == 0U) {
            return ControlClaimResult::InvalidPeer;
        }
        if (!dtls_authenticated) {
            return ControlClaimResult::Unauthenticated;
        }
        if (!heartbeat_fresh) {
            return ControlClaimResult::HeartbeatMissing;
        }
        if (owner_peer_id_ == peer_id) {
            return ControlClaimResult::AlreadyOwner;
        }
        if (owner_peer_id_ != 0U) {
            return ControlClaimResult::Busy;
        }

        owner_peer_id_ = peer_id;
        return ControlClaimResult::Granted;
    }

    [[nodiscard]] bool release(const std::uint32_t peer_id) noexcept {
        if (peer_id == 0U || owner_peer_id_ != peer_id) {
            return false;
        }
        owner_peer_id_ = 0U;
        return true;
    }

    [[nodiscard]] bool is_owner(const std::uint32_t peer_id) const noexcept {
        return peer_id != 0U && owner_peer_id_ == peer_id;
    }

    [[nodiscard]] std::uint32_t owner_peer_id() const noexcept {
        return owner_peer_id_;
    }

    [[nodiscard]] bool occupied() const noexcept { return owner_peer_id_ != 0U; }

    void reset() noexcept { owner_peer_id_ = 0U; }

private:
    std::uint32_t owner_peer_id_{0U};
};

} // namespace shahbaz::modules::wifi_link
