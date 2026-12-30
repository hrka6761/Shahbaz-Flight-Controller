/**
 * @file DtlsServer.hpp
 * @brief ESP32-S3 SoftAP and authenticated DTLS 1.2 datagram server.
 *
 * One task owns the UDP socket, every Mbed TLS context, and WifiLink. The
 * server never forwards raw UDP payloads to the application core.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "mbedtls/ctr_drbg.h"
#include "mbedtls/entropy.h"
#include "mbedtls/ssl.h"
#include "mbedtls/ssl_cookie.h"
#include "shahbaz/modules/wifi_link/WifiLink.hpp"
#include "shahbaz/platform/wifi_credentials.hpp"

namespace shahbaz::platform::esp32s3 {

struct DtlsServerCallbacks final {
    void* context{nullptr};
    bool (*publish_manual_control)(
        void*, const msg::ManualControlInput&) noexcept{nullptr};
    bool (*publish_vehicle_command)(
        void*, const msg::VehicleCommand&) noexcept{nullptr};
    void (*publish_link_status)(
        void*, std::uint32_t, const msg::LinkStatus&) noexcept{nullptr};
};

/**
 * @brief Single-task ESP32-S3 SoftAP/UDP/DTLS 1.2 transport.
 *
 * Provisioned Wi-Fi credentials are copied into bounded private storage. The
 * same passphrase bytes are used for WPA2 and DTLS PSK. The PSK identity is
 * "shahbaz:" plus the non-secret device ID. No plaintext fallback exists.
 *
 * The object must outlive the service. Start it only after the hardware and
 * provisioning layer have supplied an approved random passphrase.
 */
class DtlsServer final {
public:
    explicit DtlsServer(
        shahbaz::modules::wifi_link::WifiLink& wifi_link) noexcept;
    ~DtlsServer();

    DtlsServer(const DtlsServer&) = delete;
    DtlsServer& operator=(const DtlsServer&) = delete;
    DtlsServer(DtlsServer&&) = delete;
    DtlsServer& operator=(DtlsServer&&) = delete;

    [[nodiscard]] esp_err_t start(
        const WifiCredentialsView& credentials,
        const DtlsServerCallbacks& callbacks,
        std::uint16_t udp_port = 14550U) noexcept;
    [[nodiscard]] esp_err_t stop() noexcept;

    /** Queue shared telemetry for delivery by the transport owner task. */
    [[nodiscard]] bool broadcast_telemetry(
        const mavlink_message_t& message) noexcept;
    /** Queue station-specific telemetry (for example that station's RSSI). */
    [[nodiscard]] bool send_telemetry_to_peer(
        std::uint32_t peer_id,
        const mavlink_message_t& message) noexcept;

    [[nodiscard]] bool running() const noexcept
    {
        return running_.load(std::memory_order_acquire);
    }

private:
    static constexpr std::size_t kMaxStations = 2U;
    static constexpr std::size_t kRxDatagramQueueDepth = 4U;
    static constexpr std::size_t kTxDatagramQueueDepth = 8U;
    // A MAVLink 2 maximum packet is 287 bytes with the pinned c_library_v2
    // dialect limits; WifiLink accepts four frames (1148 bytes) per datagram.
    // DTLS 1.2 AES-GCM adds 13-byte record header + 8-byte explicit nonce +
    // 16-byte tag, so the complete protected datagram remains below 1200.
    static constexpr std::uint16_t kPathMtuBytes = 1200U;
    static constexpr std::size_t kDtlsRecordHeaderBytes = 13U;
    static constexpr std::size_t kGcmExplicitNonceBytes = 8U;
    static constexpr std::size_t kGcmTagBytes = 16U;
    static constexpr std::size_t kDtlsRecordOverheadBytes =
        kDtlsRecordHeaderBytes + kGcmExplicitNonceBytes + kGcmTagBytes;
    static constexpr std::size_t kMaxUdpDatagramBytes = kPathMtuBytes;
    static_assert(
        shahbaz::modules::wifi_link::kMaxWifiDatagramBytes +
                kDtlsRecordOverheadBytes <= kPathMtuBytes,
        "MAVLink plaintext bound plus DTLS AES-GCM record overhead exceeds path MTU");
    static constexpr std::uint64_t kHandshakeTimeoutUs = 10000000ULL;
    static constexpr std::uint64_t kPeerIdleTimeoutUs = 30000000ULL;
    static constexpr std::uint32_t kTaskStackBytes = 12288U;
    static constexpr UBaseType_t kTaskPriority = 5U;

    enum class NetworkEventType : std::uint8_t {
        StationConnected,
        StationDisconnected,
        StationIpAssigned
    };

    struct NetworkEvent final {
        NetworkEventType type{NetworkEventType::StationConnected};
        std::array<std::uint8_t, 6U> mac{};
        std::uint32_t ipv4_be{0U};
    };

    struct Station final {
        std::array<std::uint8_t, 6U> mac{};
        std::uint32_t ipv4_be{0U};
        bool connected{false};
        bool has_ip{false};
    };

    struct Datagram final {
        std::array<std::uint8_t, kMaxUdpDatagramBytes> bytes{};
        std::uint64_t received_at_us{0U};
        std::uint16_t length{0U};
    };

    struct TxDatagram final {
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
        std::uint16_t length{0U};
    };

    struct DtlsTimer final {
        std::uint64_t started_at_us{0U};
        std::uint32_t intermediate_ms{0U};
        std::uint32_t final_ms{0U};
        bool active{false};
    };

    struct Peer final {
        sockaddr_in endpoint{};
        std::array<std::uint8_t, 6U> station_mac{};
        std::array<Datagram, kRxDatagramQueueDepth> rx_queue{};
        std::array<TxDatagram, kTxDatagramQueueDepth> tx_queue{};
        std::size_t rx_head{0U};
        std::size_t rx_count{0U};
        std::size_t tx_head{0U};
        std::size_t tx_count{0U};
        std::uint32_t session_id{0U};
        std::uint64_t created_at_us{0U};
        std::uint64_t last_activity_us{0U};
        std::uint64_t last_datagram_received_at_us{0U};
        std::uint64_t last_rssi_sample_us{0U};
        std::uint32_t rx_queue_drops{0U};
        std::uint32_t tx_queue_drops{0U};
        std::int8_t rssi_dbm{0};
        DtlsServer* owner{nullptr};
        DtlsTimer timer{};
        mbedtls_ssl_context ssl{};
        bool used{false};
        bool ssl_initialized{false};
        bool authenticated{false};
        bool rssi_valid{false};
    };

    enum class TelemetryType : std::uint8_t {
        Broadcast,
        ToPeer
    };

    struct TelemetryCommand final {
        TelemetryType type{TelemetryType::Broadcast};
        std::uint32_t peer_id{0U};
        mavlink_message_t message{};
    };

    static void task_entry(void* context) noexcept;
    static void wifi_event_handler(
        void* context, esp_event_base_t event_base,
        std::int32_t event_id, void* event_data) noexcept;
    static void ip_event_handler(
        void* context, esp_event_base_t event_base,
        std::int32_t event_id, void* event_data) noexcept;

    static int psk_callback(
        void* context, mbedtls_ssl_context* ssl,
        const unsigned char* identity, std::size_t identity_length) noexcept;
    static int bio_send(
        void* context, const unsigned char* bytes, std::size_t length) noexcept;
    static int bio_receive(
        void* context, unsigned char* bytes, std::size_t length) noexcept;
    static void timer_set(
        void* context, std::uint32_t intermediate_ms,
        std::uint32_t final_ms) noexcept;
    static int timer_get(void* context) noexcept;

    static bool publish_manual_control(
        void* context, const msg::ManualControlInput& input) noexcept;
    static bool publish_vehicle_command(
        void* context, const msg::VehicleCommand& command) noexcept;
    static void send_mavlink(
        void* context, std::uint32_t peer_id,
        const mavlink_message_t& message) noexcept;
    static void publish_link_status(
        void* context, std::uint32_t peer_id,
        const msg::LinkStatus& status) noexcept;

    [[nodiscard]] esp_err_t initialize_network() noexcept;
    [[nodiscard]] esp_err_t initialize_mbedtls() noexcept;
    void cleanup_network() noexcept;
    void cleanup_queues() noexcept;
    void cleanup_mbedtls() noexcept;
    void run() noexcept;
    void process_network_events() noexcept;
    void receive_udp_datagrams() noexcept;
    void process_telemetry_commands() noexcept;
    void process_peers(std::uint64_t now_us) noexcept;
    void process_peer(Peer& peer, std::uint64_t now_us) noexcept;
    void flush_peer_tx(Peer& peer) noexcept;

    [[nodiscard]] bool begin_peer(
        Peer& peer, const sockaddr_in& endpoint,
        const Station& station, std::uint64_t now_us) noexcept;
    [[nodiscard]] bool reset_peer_handshake(Peer& peer) noexcept;
    [[nodiscard]] bool enqueue_rx(
        Peer& peer, const std::uint8_t* bytes, std::size_t length,
        std::uint64_t received_at_us) noexcept;
    [[nodiscard]] bool enqueue_tx(
        std::uint32_t peer_id, const mavlink_message_t& message) noexcept;
    [[nodiscard]] Peer* find_peer(
        const sockaddr_in& endpoint) noexcept;
    [[nodiscard]] Peer* find_peer(std::uint32_t peer_id) noexcept;
    [[nodiscard]] Station* find_station_by_ip(
        std::uint32_t ipv4_be) noexcept;
    [[nodiscard]] Station* find_station_by_mac(
        const std::uint8_t mac[6]) noexcept;
    [[nodiscard]] Peer* allocate_peer() noexcept;
    [[nodiscard]] bool station_has_peer(
        const std::uint8_t mac[6]) const noexcept;
    [[nodiscard]] bool read_station_rssi(
        const std::uint8_t mac[6], std::int8_t& rssi_dbm) const noexcept;
    void close_peer(Peer& peer, std::uint64_t now_us) noexcept;
    void free_peer_context(Peer& peer) noexcept;
    void drain_rx_queue(Peer& peer) noexcept;
    void copy_credentials(const WifiCredentialsView& credentials) noexcept;
    void wipe_credentials() noexcept;

    shahbaz::modules::wifi_link::WifiLink& wifi_link_;
    shahbaz::modules::wifi_link::WifiLinkCallbacks wifi_callbacks_{};
    DtlsServerCallbacks app_callbacks_{};
    std::array<char, 33U> ssid_{};
    std::size_t ssid_length_{0U};
    std::array<unsigned char, 63U> psk_{};
    std::size_t psk_length_{0U};
    std::array<unsigned char, 57U> psk_identity_{};
    std::size_t psk_identity_length_{0U};
    std::array<Station, kMaxStations> stations_{};
    std::array<Peer, shahbaz::modules::wifi_link::kMaxWifiLinkPeers> peers_{};
    mbedtls_entropy_context entropy_{};
    mbedtls_ctr_drbg_context ctr_drbg_{};
    mbedtls_ssl_cookie_ctx cookie_{};
    mbedtls_ssl_config ssl_config_{};
    QueueHandle_t network_event_queue_{nullptr};
    QueueHandle_t telemetry_queue_{nullptr};
    SemaphoreHandle_t stopped_semaphore_{nullptr};
    TaskHandle_t task_handle_{nullptr};
    esp_event_handler_instance_t wifi_event_instance_{nullptr};
    esp_event_handler_instance_t ip_event_instance_{nullptr};
    esp_netif_t* ap_netif_{nullptr};
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> running_{false};
    std::uint32_t next_session_id_{1U};
    std::uint16_t udp_port_{14550U};
    int socket_fd_{-1};
    bool wifi_initialized_{false};
    bool ssl_initialized_{false};
};

} // namespace shahbaz::platform::esp32s3
