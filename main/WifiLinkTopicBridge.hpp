/**
 * @file WifiLinkTopicBridge.hpp
 * @brief Owner-aware bridge from authenticated WifiLink callbacks to uORB topics.
 */
#pragma once

#include <cstdint>

#include "FlightTopics.hpp"

namespace shahbaz::app {

/**
 * @brief Adapts the authenticated transport callbacks to application topics.
 *
 * Only the peer holding the explicit WifiLink control lease may publish a
 * healthy LinkStatus. An authenticated observer's heartbeat must never keep
 * ManualControl/Commander link health alive after the controller disconnects.
 */
class WifiLinkTopicBridge final {
public:
    explicit WifiLinkTopicBridge(FlightTopics& topics) noexcept : topics_(topics) {}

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
    FlightTopics& topics_;
};

} // namespace shahbaz::app
