/**
 * @file WifiLink.hpp
 * @brief Host-testable MAVLink application policy over authenticated DTLS peers.
 *
 * The DTLS implementation belongs to platform transport (T8.4). This class
 * accepts plaintext only when its caller supplies an authenticated peer token.
 * It owns no sockets, credentials, cryptography, heap allocations or tasks.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "common/mavlink.h"
#include "messages.hpp"
#include "shahbaz/modules/wifi_link/ControlSessionManager.hpp"
#include "shahbaz/modules/wifi_link/HeartbeatMonitor.hpp"
#include "shahbaz/modules/wifi_link/MavlinkMessageMapper.hpp"
#include "shahbaz/modules/wifi_link/MavlinkParser.hpp"
#include "shahbaz/modules/wifi_link/MavlinkSequenceTracker.hpp"
#include "shahbaz/modules/wifi_link/RssiClassifier.hpp"

namespace shahbaz::platform::esp32s3 {
class DtlsServer;
}

namespace shahbaz::modules::wifi_link::testing {
class PeerSessionFactory;
}

namespace shahbaz::modules::wifi_link {

/**
 * @brief Opaque proof that the platform DTLS server completed peer auth.
 *
 * Only the ESP32-S3 DTLS server may create a production instance, after a
 * successful PSK handshake. Application code receives this handle and cannot
 * assert authentication by passing a boolean. Host tests use a dedicated mock
 * factory. The opaque ID must be unique for the lifetime of the DTLS session.
 */
class DtlsPeerSession final {
public:
    DtlsPeerSession(const DtlsPeerSession&) = delete;
    DtlsPeerSession& operator=(const DtlsPeerSession&) = delete;

    DtlsPeerSession(DtlsPeerSession&& other) noexcept : id_(other.id_)
    {
        other.id_ = 0U;
    }

    DtlsPeerSession& operator=(DtlsPeerSession&&) = delete;

    [[nodiscard]] constexpr std::uint32_t id() const noexcept { return id_; }

private:
    explicit constexpr DtlsPeerSession(const std::uint32_t id) noexcept
        : id_(id) {}

    std::uint32_t id_{0U};

    friend class shahbaz::platform::esp32s3::DtlsServer;
    friend class testing::PeerSessionFactory;
};

inline constexpr std::size_t kMaxWifiLinkPeers = 2U;
// Cap each authenticated UDP datagram to four maximum-size MAVLink 2 frames.
// This is an ingress resource bound, not a new packet format.
inline constexpr std::size_t kMaxWifiDatagramBytes =
    4U * static_cast<std::size_t>(MAVLINK_MAX_PACKET_LEN);

struct WifiLinkConfig final {
    MavlinkTarget target{};
    HeartbeatConfig heartbeat{};
    RssiThresholds rssi{};
    std::uint64_t rssi_max_age_us{250000U};

    [[nodiscard]] bool valid() const noexcept
    {
        return target.system_id != 0U && target.component_id != 0U &&
               heartbeat.valid() && rssi_max_age_us > 0U;
    }
};

enum class WifiLinkReceiveStatus : std::uint8_t {
    Accepted,
    InvalidArgument,
    InvalidPeerSession,
    PeerCapacityExceeded,
    DatagramTooLarge,
    InvalidConfiguration
};

struct WifiLinkReceiveResult final {
    WifiLinkReceiveStatus status{WifiLinkReceiveStatus::InvalidArgument};
    std::size_t parsed_frames{0U};
};

struct WifiLinkCallbacks final {
    void* context{nullptr};
    bool (*publish_manual_control)(
        void*, const msg::ManualControlInput&) noexcept{nullptr};
    bool (*publish_vehicle_command)(
        void*, const msg::VehicleCommand&) noexcept{nullptr};
    void (*send_mavlink)(
        void*, std::uint32_t, const mavlink_message_t&) noexcept{nullptr};
    void (*publish_link_status)(
        void*, std::uint32_t, const msg::LinkStatus&) noexcept{nullptr};
};

/**
 * @brief MAVLink application policy for a small, fixed number of DTLS peers.
 *
 * Each authenticated peer has an independent parser, packet-order tracker and
 * GCS heartbeat monitor. Peers may observe while connected, but only the peer
 * holding the explicit control lease may issue manual input or vehicle
 * commands. DTLS—not this class—provides peer authentication, confidentiality
 * and datagram replay protection.
 *
 * Call receive() only with authenticated/decrypted datagram bytes from the
 * secure transport. Call transport_closed() on DTLS close and tick() from a
 * monotonic periodic context to expire stale heartbeats and leases.
 *
 * This class is deliberately lock-free and not thread-safe. All public methods
 * must be serialized by one transport executor/task. Callbacks execute inline,
 * must be non-blocking, and must not re-enter WifiLink.
 */
class WifiLink final {
public:
    explicit WifiLink(const WifiLinkConfig& config = {}) noexcept
        : config_(config), valid_config_(config_.valid())
    {
        for (auto& peer : peers_) {
            peer.heartbeat = HeartbeatMonitor(config_.heartbeat);
        }
    }

    WifiLink(const WifiLink&) = delete;
    WifiLink& operator=(const WifiLink&) = delete;

    [[nodiscard]] bool valid_config() const noexcept { return valid_config_; }
    [[nodiscard]] std::uint32_t owner_peer_id() const noexcept
    {
        return sessions_.owner_peer_id();
    }
    [[nodiscard]] bool awaiting_takeover() const noexcept
    {
        return awaiting_takeover_;
    }

    [[nodiscard]] WifiLinkReceiveResult receive(
        const DtlsPeerSession& dtls_peer,
        const std::int8_t rssi_dbm,
        const bool rssi_valid,
        const std::uint8_t* datagram,
        const std::size_t length,
        const std::uint64_t received_at_us,
        const WifiLinkCallbacks& callbacks) noexcept
    {
        return receive_impl(
            dtls_peer, rssi_dbm, true, rssi_valid,
            rssi_valid ? received_at_us : 0U,
            datagram, length, received_at_us, callbacks);
    }

    /**
     * @brief Receive authenticated plaintext while preserving the RSSI sample time.
     *
     * A transport may sample station RSSI less often than it receives UDP
     * datagrams. Pass the original monotonic sample timestamp on each datagram;
     * this prevents network traffic from making an old radio measurement look
     * new. If no valid sample is available, the previous sample ages naturally.
     */
    [[nodiscard]] WifiLinkReceiveResult receive_with_rssi_sample(
        const DtlsPeerSession& dtls_peer,
        const std::int8_t rssi_dbm,
        const bool rssi_sample_valid,
        const std::uint64_t rssi_timestamp_sample_us,
        const std::uint8_t* datagram,
        const std::size_t length,
        const std::uint64_t received_at_us,
        const WifiLinkCallbacks& callbacks) noexcept
    {
        const bool update_rssi =
            rssi_sample_valid && rssi_timestamp_sample_us != 0U &&
            received_at_us != 0U &&
            rssi_timestamp_sample_us <= received_at_us;
        return receive_impl(
            dtls_peer, rssi_dbm, update_rssi, rssi_sample_valid,
            rssi_timestamp_sample_us,
            datagram, length, received_at_us, callbacks);
    }

    /** @brief Expire stale GCS heartbeats and publish current status for peers. */
    void tick(
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) noexcept
    {
        if (!valid_config_ || now_us == 0U) {
            return;
        }

        last_now_us_ = now_us;
        for (auto& peer : peers_) {
            if (!peer.occupied) {
                continue;
            }

            if (sessions_.is_owner(peer.peer_id) &&
                !peer.heartbeat.fresh(peer.peer_id, now_us)) {
                release_owner(peer.peer_id);
            }
            publish_status(peer, now_us, callbacks);
        }
    }

    /** @brief Must be called when the transport closes or discards a DTLS peer. */
    void transport_closed(
        const std::uint32_t peer_id,
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) noexcept
    {
        if (peer_id == 0U || now_us == 0U) {
            return;
        }
        last_now_us_ = now_us;
        release_owner(peer_id);
        if (PeerState* peer = find_peer(peer_id); peer != nullptr) {
            if (callbacks.publish_link_status != nullptr) {
                msg::LinkStatus closed = make_link_status(*peer, now_us);
                closed.connected = false;
                closed.heartbeat_valid = false;
                closed.active_client_id = 0U;
                closed.rssi_dbm = 0;
                closed.signal_quality = msg::SignalQuality::Unknown;
                callbacks.publish_link_status(
                    callbacks.context, peer_id, closed);
            }
            *peer = PeerState{};
            peer->heartbeat = HeartbeatMonitor(config_.heartbeat);
        }
        publish_all_status(now_us, callbacks);
    }

    /**
     * @brief Send a peer-specific telemetry message over that authenticated DTLS session.
     *
     * Use this for measurements such as RSSI that differ by station. Sensor
     * telemetry shared by all stations may use broadcast_telemetry().
     */
    [[nodiscard]] bool send_telemetry_to_peer(
        const DtlsPeerSession& dtls_peer,
        const mavlink_message_t& message,
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) const noexcept
    {
        const std::uint32_t peer_id = dtls_peer.id();
        if (peer_id == 0U || !outbound_message_valid(message, now_us, callbacks)) {
            return false;
        }
        const PeerState* peer = find_peer(peer_id);
        if (peer == nullptr || !peer->heartbeat.fresh(peer_id, now_us)) {
            return false;
        }
        callbacks.send_mavlink(callbacks.context, peer_id, message);
        return true;
    }

    /** @brief Send telemetry to every authenticated peer with a fresh heartbeat. */
    [[nodiscard]] std::size_t broadcast_telemetry(
        const mavlink_message_t& message,
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) const noexcept
    {
        if (!outbound_message_valid(message, now_us, callbacks)) {
            return 0U;
        }

        std::size_t sent = 0U;
        for (const auto& peer : peers_) {
            if (peer.occupied && peer.heartbeat.fresh(peer.peer_id, now_us)) {
                callbacks.send_mavlink(callbacks.context, peer.peer_id, message);
                ++sent;
            }
        }
        return sent;
    }

    [[nodiscard]] msg::LinkStatus link_status(
        const std::uint32_t peer_id,
        const std::uint64_t now_us) const noexcept
    {
        const PeerState* peer = find_peer(peer_id);
        if (peer == nullptr || now_us == 0U) {
            return {};
        }
        return make_link_status(*peer, now_us);
    }

private:
    struct PeerState final {
        std::uint32_t peer_id{0U};
        MavlinkParser parser{};
        MavlinkSequenceTracker sequence{};
        HeartbeatMonitor heartbeat{};
        std::int8_t rssi_dbm{0};
        std::uint64_t rssi_timestamp_sample_us{0U};
        bool rssi_valid{false};
        bool occupied{false};
    };

    struct DispatchContext final {
        WifiLink* self{nullptr};
        PeerState* peer{nullptr};
        std::uint64_t received_at_us{0U};
        const WifiLinkCallbacks* callbacks{nullptr};
    };

    [[nodiscard]] WifiLinkReceiveResult receive_impl(
        const DtlsPeerSession& dtls_peer,
        const std::int8_t rssi_dbm,
        const bool update_rssi,
        const bool rssi_valid,
        const std::uint64_t rssi_timestamp_sample_us,
        const std::uint8_t* datagram,
        const std::size_t length,
        const std::uint64_t received_at_us,
        const WifiLinkCallbacks& callbacks) noexcept
    {
        if (!valid_config_) {
            return {WifiLinkReceiveStatus::InvalidConfiguration, 0U};
        }
        const std::uint32_t peer_id = dtls_peer.id();
        if (peer_id == 0U) {
            return {WifiLinkReceiveStatus::InvalidPeerSession, 0U};
        }
        if (datagram == nullptr || length == 0U || received_at_us == 0U) {
            return {WifiLinkReceiveStatus::InvalidArgument, 0U};
        }
        if (length > kMaxWifiDatagramBytes) {
            return {WifiLinkReceiveStatus::DatagramTooLarge, 0U};
        }

        PeerState* peer = find_peer(peer_id);
        if (peer == nullptr) {
            peer = allocate_peer(peer_id);
        }
        if (peer == nullptr) {
            return {WifiLinkReceiveStatus::PeerCapacityExceeded, 0U};
        }

        if (update_rssi &&
            rssi_timestamp_sample_us >= peer->rssi_timestamp_sample_us) {
            peer->rssi_dbm = rssi_dbm;
            peer->rssi_valid = rssi_valid;
            peer->rssi_timestamp_sample_us =
                rssi_valid ? rssi_timestamp_sample_us : 0U;
        }

        DispatchContext dispatch{this, peer, received_at_us, &callbacks};
        const std::size_t parsed = peer->parser.feed(
            datagram, length, &WifiLink::dispatch_message, &dispatch);
        last_now_us_ = received_at_us;
        publish_status(*peer, received_at_us, callbacks);
        return {WifiLinkReceiveStatus::Accepted, parsed};
    }

    [[nodiscard]] bool outbound_message_valid(
        const mavlink_message_t& message,
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) const noexcept
    {
        return valid_config_ && now_us != 0U &&
               message.magic == MAVLINK_STX && message.len != 0U &&
               message.sysid == config_.target.system_id &&
               message.compid == config_.target.component_id &&
               message.incompat_flags == 0U &&
               callbacks.send_mavlink != nullptr;
    }

    [[nodiscard]] PeerState* find_peer(const std::uint32_t peer_id) noexcept
    {
        for (auto& peer : peers_) {
            if (peer.occupied && peer.peer_id == peer_id) {
                return &peer;
            }
        }
        return nullptr;
    }

    [[nodiscard]] const PeerState* find_peer(
        const std::uint32_t peer_id) const noexcept
    {
        for (const auto& peer : peers_) {
            if (peer.occupied && peer.peer_id == peer_id) {
                return &peer;
            }
        }
        return nullptr;
    }

    [[nodiscard]] PeerState* allocate_peer(const std::uint32_t peer_id) noexcept
    {
        for (auto& peer : peers_) {
            if (!peer.occupied) {
                peer = PeerState{};
                peer.peer_id = peer_id;
                peer.heartbeat = HeartbeatMonitor(config_.heartbeat);
                peer.occupied = true;
                return &peer;
            }
        }
        return nullptr;
    }

    static void dispatch_message(
        void* context,
        const mavlink_message_t& message) noexcept
    {
        auto* dispatch = static_cast<DispatchContext*>(context);
        if (dispatch == nullptr || dispatch->self == nullptr ||
            dispatch->peer == nullptr || dispatch->callbacks == nullptr) {
            return;
        }
        dispatch->self->handle_message(
            *dispatch->peer, message, dispatch->received_at_us,
            *dispatch->callbacks);
    }

    void handle_message(
        PeerState& peer,
        const mavlink_message_t& message,
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) noexcept
    {
        // Once the first valid GCS HEARTBEAT binds this DTLS peer to a MAVLink
        // source identity, filter other source IDs before touching sequence
        // state. This prevents a second component from hijacking the session
        // or advancing its packet window.
        if (peer.heartbeat.seen() &&
            (message.sysid != peer.heartbeat.source_system_id() ||
             message.compid != peer.heartbeat.source_component_id())) {
            return;
        }

        const SequenceObservation sequence = peer.sequence.observe(message.seq);
        if (sequence.status != SequenceStatus::Accepted) {
            return;
        }

        if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            (void)peer.heartbeat.observe(peer.peer_id, message, now_us);
            return;
        }

        // TIMESYNC is transport-scoped and safe before control ownership. The
        // response is sent only to the authenticated DTLS peer that asked.
        if (message.msgid == MAVLINK_MSG_ID_TIMESYNC) {
            handle_timesync(peer.peer_id, message, now_us, callbacks);
            return;
        }

        // COMMAND_LONG is acknowledged even before a fresh heartbeat exists,
        // but no control action is accepted until that heartbeat is fresh.
        if (message.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            handle_command(peer, message, sequence.extended_sequence,
                           now_us, callbacks);
            return;
        }

        if (!peer.heartbeat.fresh(peer.peer_id, now_us)) {
            return;
        }

        if (message.msgid == MAVLINK_MSG_ID_MANUAL_CONTROL) {
            if (!sessions_.is_owner(peer.peer_id) ||
                callbacks.publish_manual_control == nullptr) {
                return;
            }

            msg::ManualControlInput input{};
            const MappingStatus result = MavlinkMessageMapper::manual_control(
                message, config_.target, peer.peer_id,
                sequence.extended_sequence, now_us, input);
            if (result == MappingStatus::Accepted) {
                (void)callbacks.publish_manual_control(callbacks.context, input);
            }
        }
    }

    void handle_command(
        PeerState& peer,
        const mavlink_message_t& message,
        const std::uint32_t extended_sequence,
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) noexcept
    {
        mavlink_command_long_t wire{};
        mavlink_msg_command_long_decode(&message, &wire);

        // Do not respond to commands addressed to another system/component.
        if (wire.target_system != config_.target.system_id ||
            (wire.target_component != 0U &&
             wire.target_component != config_.target.component_id)) {
            return;
        }

        if (!peer.heartbeat.fresh(peer.peer_id, now_us)) {
            send_ack(peer.peer_id, message, wire.command,
                     MAV_RESULT_TEMPORARILY_REJECTED, callbacks);
            return;
        }

        if (wire.command == MAV_CMD_USER_1) {
            msg::VehicleCommand claim{};
            const MappingStatus mapped = MavlinkMessageMapper::command_long(
                message, config_.target, peer.peer_id,
                extended_sequence, now_us, claim);
            if (mapped != MappingStatus::Accepted) {
                send_ack(peer.peer_id, message, wire.command,
                         result_for_mapping(mapped), callbacks);
                return;
            }

            const ControlClaimResult result = sessions_.claim(
                peer.peer_id, true,
                peer.heartbeat.fresh(peer.peer_id, now_us));
            if (result == ControlClaimResult::Granted ||
                result == ControlClaimResult::AlreadyOwner) {
                if (result == ControlClaimResult::Granted) {
                    ++control_lease_generation_;
                    if (control_lease_generation_ == 0U) {
                        ++control_lease_generation_;
                    }
                }
                awaiting_takeover_ = false;
                send_ack(peer.peer_id, message, wire.command,
                         MAV_RESULT_ACCEPTED, callbacks);
            } else if (result == ControlClaimResult::HeartbeatMissing) {
                send_ack(peer.peer_id, message, wire.command,
                         MAV_RESULT_TEMPORARILY_REJECTED, callbacks);
            } else {
                send_ack(peer.peer_id, message, wire.command,
                         MAV_RESULT_TEMPORARILY_REJECTED, callbacks);
            }
            return;
        }

        if (!sessions_.is_owner(peer.peer_id)) {
            send_ack(peer.peer_id, message, wire.command,
                     MAV_RESULT_TEMPORARILY_REJECTED, callbacks);
            return;
        }

        msg::VehicleCommand command{};
        const MappingStatus mapped = MavlinkMessageMapper::command_long(
            message, config_.target, peer.peer_id,
            extended_sequence, now_us, command);
        if (mapped != MappingStatus::Accepted) {
            send_ack(peer.peer_id, message, wire.command,
                     result_for_mapping(mapped), callbacks);
            return;
        }

        const bool queued = callbacks.publish_vehicle_command != nullptr &&
            callbacks.publish_vehicle_command(callbacks.context, command);
        send_ack(peer.peer_id, message, wire.command,
                 queued ? MAV_RESULT_ACCEPTED : MAV_RESULT_TEMPORARILY_REJECTED,
                 callbacks);
    }

    [[nodiscard]] static std::uint8_t result_for_mapping(
        const MappingStatus status) noexcept
    {
        switch (status) {
        case MappingStatus::Accepted:
            return MAV_RESULT_ACCEPTED;
        case MappingStatus::UnsupportedCommand:
            return MAV_RESULT_UNSUPPORTED;
        case MappingStatus::InvalidPeer:
        case MappingStatus::InvalidAxis:
        case MappingStatus::InvalidParameter:
        case MappingStatus::WrongMessage:
        case MappingStatus::WrongTarget:
        default:
            return MAV_RESULT_DENIED;
        }
    }

    void handle_timesync(
        const std::uint32_t peer_id,
        const mavlink_message_t& request,
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) const noexcept
    {
        if (peer_id == 0U || now_us == 0U ||
            callbacks.send_mavlink == nullptr ||
            now_us > static_cast<std::uint64_t>(
                std::numeric_limits<std::int64_t>::max() / 1000)) {
            return;
        }

        mavlink_timesync_t wire{};
        mavlink_msg_timesync_decode(&request, &wire);

        // A response (tc1 != 0), empty timestamp, or request addressed to
        // another system/component must not trigger another response.
        if (wire.tc1 != 0 || wire.ts1 <= 0 ||
            (wire.target_system != 0U &&
             wire.target_system != config_.target.system_id) ||
            (wire.target_component != 0U &&
             wire.target_component != config_.target.component_id)) {
            return;
        }

        // MAVLink TIMESYNC timestamps are nanoseconds. Runtime monotonic time
        // is microseconds, so convert with an explicit overflow guard above.
        const auto controller_time_ns =
            static_cast<std::int64_t>(now_us * 1000U);
        mavlink_message_t response{};
        (void)mavlink_msg_timesync_pack(
            config_.target.system_id, config_.target.component_id,
            &response, controller_time_ns, wire.ts1,
            request.sysid, request.compid);
        callbacks.send_mavlink(callbacks.context, peer_id, response);
    }

    void send_ack(
        const std::uint32_t peer_id,
        const mavlink_message_t& request,
        const std::uint16_t command,
        const std::uint8_t result,
        const WifiLinkCallbacks& callbacks) const noexcept
    {
        if (callbacks.send_mavlink == nullptr) {
            return;
        }
        mavlink_message_t acknowledgement{};
        (void)mavlink_msg_command_ack_pack(
            config_.target.system_id, config_.target.component_id,
            &acknowledgement, command, result, UINT8_MAX, 0,
            request.sysid, request.compid);
        callbacks.send_mavlink(
            callbacks.context, peer_id, acknowledgement);
    }

    void release_owner(const std::uint32_t peer_id) noexcept
    {
        if (sessions_.release(peer_id)) {
            awaiting_takeover_ = true;
        }
    }

    [[nodiscard]] msg::LinkStatus make_link_status(
        const PeerState& peer,
        const std::uint64_t now_us) const noexcept
    {
        msg::LinkStatus status{};
        status.timestamp = now_us;
        status.timestamp_sample = peer.heartbeat.last_heartbeat_us();
        const bool rssi_fresh = peer.rssi_valid &&
            peer.rssi_timestamp_sample_us != 0U &&
            now_us >= peer.rssi_timestamp_sample_us &&
            (now_us - peer.rssi_timestamp_sample_us) <= config_.rssi_max_age_us;
        status.rssi_timestamp_sample = peer.rssi_timestamp_sample_us;
        status.rssi_dbm = rssi_fresh ? peer.rssi_dbm : 0;
        status.signal_quality = RssiClassifier::classify(
            peer.rssi_dbm, rssi_fresh, config_.rssi);
        status.heartbeat_valid = peer.heartbeat.fresh(peer.peer_id, now_us);
        status.connected = status.heartbeat_valid;
        status.active_client_id = sessions_.is_owner(peer.peer_id)
            ? peer.peer_id : 0U;
        status.awaiting_takeover = awaiting_takeover_;
        status.control_lease_generation = control_lease_generation_;
        const std::uint64_t age = peer.heartbeat.age_us(now_us);
        if (age != std::numeric_limits<std::uint64_t>::max()) {
            status.comms_lost_ms = static_cast<std::uint32_t>(
                std::min<std::uint64_t>(age / 1000U, UINT32_MAX));
        }
        status.valid = true;
        return status;
    }

    void publish_status(
        const PeerState& peer,
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) const noexcept
    {
        if (callbacks.publish_link_status == nullptr) {
            return;
        }
        callbacks.publish_link_status(
            callbacks.context, peer.peer_id,
            make_link_status(peer, now_us));
    }

    void publish_all_status(
        const std::uint64_t now_us,
        const WifiLinkCallbacks& callbacks) const noexcept
    {
        if (now_us == 0U) {
            return;
        }
        for (const auto& peer : peers_) {
            if (peer.occupied) {
                publish_status(peer, now_us, callbacks);
            }
        }
    }

    WifiLinkConfig config_{};
    std::array<PeerState, kMaxWifiLinkPeers> peers_{};
    ControlSessionManager sessions_{};
    std::uint64_t last_now_us_{0U};
    bool valid_config_{false};
    bool awaiting_takeover_{false};
    std::uint32_t control_lease_generation_{0U};
};

} // namespace shahbaz::modules::wifi_link
