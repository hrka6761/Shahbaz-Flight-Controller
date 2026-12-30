/**
 * @file WifiLinkTopicBridge.hpp
 * @brief Owner-aware and peer-scoped bridge from WifiLink callbacks to uORB.
 */
#pragma once

#include <array>
#include <cstdint>

#include "FlightTopics.hpp"
#include "shahbaz/modules/wifi_link/MavlinkTelemetryEncoder.hpp"

namespace shahbaz::app {

/**
 * @brief Connects authenticated WifiLink callbacks to application topics.
 *
 * Shared controller health is published only for the current control owner.
 * RSSI and quality are encoded and sent back to the exact authenticated peer
 * whose measurement produced them; they are never broadcast to other stations.
 */
class WifiLinkTopicBridge final {
public:
    using PeerSender = bool (*)(
        void*, std::uint32_t, const mavlink_message_t&) noexcept;

    static constexpr std::size_t kMaxPeerSessions = 2U;
    static constexpr std::uint64_t kPeerTelemetryRetryIntervalUs = 100000ULL;

    explicit WifiLinkTopicBridge(
        FlightTopics& topics,
        PeerSender peer_sender = nullptr,
        void* peer_sender_context = nullptr,
        const modules::wifi_link::MavlinkIdentity& identity = {},
        const modules::wifi_link::TelemetryFreshnessConfig& freshness = {}) noexcept
        : topics_(topics),
          peer_sender_(peer_sender),
          peer_sender_context_(peer_sender_context),
          identity_(identity),
          freshness_(freshness)
    {
    }

    WifiLinkTopicBridge(const WifiLinkTopicBridge&) = delete;
    WifiLinkTopicBridge& operator=(const WifiLinkTopicBridge&) = delete;

    [[nodiscard]] static bool publish_manual_control(
        void* context, const msg::ManualControlInput& input) noexcept
    {
        auto* const bridge = static_cast<WifiLinkTopicBridge*>(context);
        return bridge != nullptr &&
            bridge->topics_.manual_control_input.publish(input) != 0U;
    }

    [[nodiscard]] static bool publish_vehicle_command(
        void* context, const msg::VehicleCommand& command) noexcept
    {
        auto* const bridge = static_cast<WifiLinkTopicBridge*>(context);
        return bridge != nullptr &&
            bridge->topics_.vehicle_command.publish(command) != 0U;
    }

    static void publish_link_status(
        void* context, const std::uint32_t peer_id,
        const msg::LinkStatus& status) noexcept
    {
        auto* const bridge = static_cast<WifiLinkTopicBridge*>(context);
        if (bridge == nullptr) {
            return;
        }

        bridge->send_peer_signal_quality(peer_id, status);

        // A healthy status is accepted only from the current control owner.
        if (peer_id != 0U && status.active_client_id == peer_id) {
            bridge->owner_peer_id_ = peer_id;
            (void)bridge->topics_.link_status.publish(status);
            return;
        }

        // WifiLink reports active_client_id == 0 for both an observer and a
        // disconnected peer. Only the peer we previously observed as owner
        // may publish the global lost-owner transition. An observer closing
        // must never trigger Commander failsafe while the owner is alive.
        if (peer_id != 0U && peer_id == bridge->owner_peer_id_ &&
            status.active_client_id == 0U && !status.heartbeat_valid) {
            bridge->owner_peer_id_ = 0U;
            msg::LinkStatus disconnected = status;
            disconnected.connected = false;
            disconnected.heartbeat_valid = false;
            disconnected.active_client_id = 0U;
            disconnected.rssi_dbm = 0;
            disconnected.rssi_timestamp_sample = 0U;
            disconnected.signal_quality = msg::SignalQuality::Unknown;
            (void)bridge->topics_.link_status.publish(disconnected);
        }
    }

private:
    struct PeerSignalState final {
        std::uint32_t peer_id{0U};
        std::uint64_t last_sample_us{0U};
        std::uint64_t last_attempt_us{0U};
        bool quality_retry_pending{false};
        bool rssi_retry_pending{false};
    };

    [[nodiscard]] PeerSignalState* find_peer_state(
        const std::uint32_t peer_id) noexcept
    {
        for (auto& state : peer_states_) {
            if (state.peer_id == peer_id) {
                return &state;
            }
        }
        for (auto& state : peer_states_) {
            if (state.peer_id == 0U) {
                state = PeerSignalState{};
                state.peer_id = peer_id;
                return &state;
            }
        }
        // WifiLink/DTLS limit the runtime to two peers. If a disconnect
        // callback was lost, reuse the least recently attempted slot.
        PeerSignalState* oldest = &peer_states_[0U];
        for (auto& state : peer_states_) {
            if (state.last_attempt_us < oldest->last_attempt_us) {
                oldest = &state;
            }
        }
        *oldest = PeerSignalState{};
        oldest->peer_id = peer_id;
        return oldest;
    }

    void release_peer_state(const std::uint32_t peer_id) noexcept
    {
        for (auto& state : peer_states_) {
            if (state.peer_id == peer_id) {
                state = PeerSignalState{};
                return;
            }
        }
    }

    void send_peer_signal_quality(
        const std::uint32_t peer_id,
        const msg::LinkStatus& status) noexcept
    {
        if (peer_id == 0U || peer_sender_ == nullptr) {
            return;
        }
        if (!status.valid || !status.connected || !status.heartbeat_valid) {
            release_peer_state(peer_id);
            return;
        }
        if (status.rssi_timestamp_sample == 0U) {
            return;
        }

        PeerSignalState* const state = find_peer_state(peer_id);
        const bool new_sample =
            status.rssi_timestamp_sample != state->last_sample_us;
        const bool retry_due =
            status.timestamp < state->last_attempt_us ||
            status.timestamp - state->last_attempt_us >= kPeerTelemetryRetryIntervalUs;
        const bool retry_quality = !new_sample &&
            state->quality_retry_pending && retry_due;
        const bool retry_rssi = !new_sample &&
            state->rssi_retry_pending && retry_due;
        if (!new_sample && !retry_quality && !retry_rssi) {
            return;
        }

        if (new_sample) {
            state->last_sample_us = status.rssi_timestamp_sample;
            state->quality_retry_pending = false;
            state->rssi_retry_pending = false;
        }
        state->last_attempt_us = status.timestamp;

        if (new_sample || retry_quality) {
            mavlink_message_t quality{};
            if (modules::wifi_link::MavlinkTelemetryEncoder::wifi_quality(
                    status, status.timestamp, identity_, quality, freshness_)) {
                state->quality_retry_pending = !peer_sender_(
                    peer_sender_context_, peer_id, quality);
            } else {
                // Invalid/unknown/stale quality is omitted until a new sample.
                state->quality_retry_pending = false;
            }
        }

        if (new_sample || retry_rssi) {
            mavlink_message_t rssi{};
            if (modules::wifi_link::MavlinkTelemetryEncoder::wifi_rssi(
                    status, status.timestamp, identity_, rssi, freshness_)) {
                state->rssi_retry_pending = !peer_sender_(
                    peer_sender_context_, peer_id, rssi);
            } else {
                state->rssi_retry_pending = false;
            }
        }
    }

    FlightTopics& topics_;
    std::uint32_t owner_peer_id_{0U};
    PeerSender peer_sender_{nullptr};
    void* peer_sender_context_{nullptr};
    modules::wifi_link::MavlinkIdentity identity_{};
    modules::wifi_link::TelemetryFreshnessConfig freshness_{};
    std::array<PeerSignalState, kMaxPeerSessions> peer_states_{};
};

} // namespace shahbaz::app
