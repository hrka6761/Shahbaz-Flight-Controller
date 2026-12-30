/**
 * @file WifiLinkTopicBridge.hpp
 * @brief Owner-aware and peer-scoped bridge from WifiLink callbacks to uORB.
 */
#pragma once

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
            (void)bridge->topics_.link_status.publish(status);
            return;
        }

        // A disconnected/expired owner emits active_client_id == 0 and an
        // invalid heartbeat. Propagate that loss even if an observer remains.
        // Observer heartbeats are ignored and cannot mask the owner timeout.
        if (status.active_client_id == 0U && !status.heartbeat_valid) {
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
    void send_peer_signal_quality(
        const std::uint32_t peer_id,
        const msg::LinkStatus& status) const noexcept
    {
        if (peer_sender_ == nullptr || peer_id == 0U) {
            return;
        }

        mavlink_message_t quality{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::wifi_quality(
                status, status.timestamp, identity_, quality, freshness_)) {
            (void)peer_sender_(peer_sender_context_, peer_id, quality);
        }

        mavlink_message_t rssi{};
        if (modules::wifi_link::MavlinkTelemetryEncoder::wifi_rssi(
                status, status.timestamp, identity_, rssi, freshness_)) {
            (void)peer_sender_(peer_sender_context_, peer_id, rssi);
        }
    }

    FlightTopics& topics_;
    PeerSender peer_sender_{nullptr};
    void* peer_sender_context_{nullptr};
    modules::wifi_link::MavlinkIdentity identity_{};
    modules::wifi_link::TelemetryFreshnessConfig freshness_{};
};

} // namespace shahbaz::app
