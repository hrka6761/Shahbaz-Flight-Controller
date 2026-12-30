/**
 * @file DtlsServer.cpp
 * @brief ESP-IDF 5.4.4 SoftAP and Mbed TLS DTLS 1.2 server.
 */
#include "DtlsServer.hpp"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstring>
#include <unistd.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi_default.h"
#include "fcntl.h"
#include "mbedtls/dhm.h"
#include "mbedtls/ssl_ciphersuites.h"
#include "shahbaz/platform/hrt.hpp"

namespace shahbaz::platform::esp32s3 {
namespace {
constexpr const char* kTag = "shahbaz_dtls";
constexpr std::uint32_t kLinkTickPeriodUs = 20000U;
constexpr std::uint32_t kRssiSamplePeriodUs = 250000U;
constexpr std::uint32_t kSocketReceiveBurst = 8U;
constexpr std::uint32_t kPskIdentityPrefixLength = 8U;
constexpr char kPskIdentityPrefix[] = "shahbaz:";

void secure_zero(void* memory, const std::size_t length) noexcept
{
    auto* bytes = static_cast<volatile unsigned char*>(memory);
    for (std::size_t i = 0U; i < length; ++i) {
        bytes[i] = 0U;
    }
}

[[nodiscard]] bool same_mac(
    const std::uint8_t left[6], const std::uint8_t right[6]) noexcept
{
    std::uint8_t difference = 0U;
    for (std::size_t i = 0U; i < 6U; ++i) {
        difference = static_cast<std::uint8_t>(difference | (left[i] ^ right[i]));
    }
    return difference == 0U;
}

[[nodiscard]] bool same_endpoint(
    const sockaddr_in& left, const sockaddr_in& right) noexcept
{
    return left.sin_family == AF_INET && right.sin_family == AF_INET &&
           left.sin_port == right.sin_port &&
           left.sin_addr.s_addr == right.sin_addr.s_addr;
}

[[nodiscard]] bool is_retryable_ssl_error(const int result) noexcept
{
    return result == MBEDTLS_ERR_SSL_WANT_READ ||
           result == MBEDTLS_ERR_SSL_WANT_WRITE;
}
} // namespace

DtlsServer::DtlsServer(
    shahbaz::modules::wifi_link::WifiLink& wifi_link) noexcept
    : wifi_link_(wifi_link)
{
}

DtlsServer::~DtlsServer()
{
    if ((running() || task_handle_ != nullptr) && stop() != ESP_OK) {
        // Do not let a live FreeRTOS task retain a pointer to a destroyed owner.
        while (running()) {
            vTaskDelay(pdMS_TO_TICKS(10U));
        }
    }
    if (stopped_semaphore_ != nullptr) {
        vSemaphoreDelete(stopped_semaphore_);
        stopped_semaphore_ = nullptr;
    }
    if (network_event_queue_ != nullptr) {
        vQueueDelete(network_event_queue_);
        network_event_queue_ = nullptr;
    }
    cleanup_queues();
}

esp_err_t DtlsServer::start(
    const WifiCredentialsView& credentials,
    const DtlsServerCallbacks& callbacks,
    const std::uint16_t udp_port) noexcept
{
    if (running() || task_handle_ != nullptr || stopped_semaphore_ != nullptr ||
        udp_port == 0U || !wifi_link_.valid_config() ||
        !valid_wifi_credentials(credentials)) {
        return ESP_ERR_INVALID_ARG;
    }

    udp_port_ = udp_port;
    app_callbacks_ = callbacks;
    stop_requested_.store(false, std::memory_order_release);
    copy_credentials(credentials);

    if (network_event_queue_ == nullptr) {
        network_event_queue_ = xQueueCreate(8U, sizeof(NetworkEvent));
    } else {
        (void)xQueueReset(network_event_queue_);
    }
    if (telemetry_queue_ == nullptr) {
        telemetry_queue_ = xQueueCreate(16U, sizeof(TelemetryCommand));
    } else {
        (void)xQueueReset(telemetry_queue_);
    }
    stopped_semaphore_ = xSemaphoreCreateBinary();
    if (network_event_queue_ == nullptr || telemetry_queue_ == nullptr ||
        stopped_semaphore_ == nullptr) {
        cleanup_network();
        cleanup_mbedtls();
        cleanup_queues();
        if (stopped_semaphore_ != nullptr) {
            vSemaphoreDelete(stopped_semaphore_);
            stopped_semaphore_ = nullptr;
        }
        return ESP_ERR_NO_MEM;
    }

    esp_err_t result = initialize_mbedtls();
    if (result == ESP_OK) {
        result = initialize_network();
    }
    if (result != ESP_OK) {
        cleanup_network();
        cleanup_mbedtls();
        cleanup_queues();
        if (stopped_semaphore_ != nullptr) {
            vSemaphoreDelete(stopped_semaphore_);
            stopped_semaphore_ = nullptr;
        }
        return result;
    }

    running_.store(true, std::memory_order_release);
    const BaseType_t task_result = xTaskCreatePinnedToCore(
        &DtlsServer::task_entry, "shz_dtls", kTaskStackBytes,
        this, kTaskPriority, &task_handle_, 0);
    if (task_result != pdPASS) {
        running_.store(false, std::memory_order_release);
        cleanup_network();
        cleanup_mbedtls();
        cleanup_queues();
        if (stopped_semaphore_ != nullptr) {
            vSemaphoreDelete(stopped_semaphore_);
            stopped_semaphore_ = nullptr;
        }
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(kTag, "SoftAP started; UDP port=%u, peers=%u, DTLS 1.2 required",
             static_cast<unsigned>(udp_port_),
             static_cast<unsigned>(shahbaz::modules::wifi_link::kMaxWifiLinkPeers));
    return ESP_OK;
}

esp_err_t DtlsServer::stop() noexcept
{
    if (task_handle_ != nullptr &&
        xTaskGetCurrentTaskHandle() == task_handle_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!running()) {
        if (stopped_semaphore_ != nullptr) {
            (void)xSemaphoreTake(stopped_semaphore_, 0U);
            vSemaphoreDelete(stopped_semaphore_);
            stopped_semaphore_ = nullptr;
            task_handle_ = nullptr;
        }
        return ESP_OK;
    }
    stop_requested_.store(true, std::memory_order_release);
    if (task_handle_ != nullptr) {
        xTaskNotifyGive(task_handle_);
    }
    if (stopped_semaphore_ == nullptr ||
        xSemaphoreTake(stopped_semaphore_, pdMS_TO_TICKS(7000U)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    while (running()) {
        taskYIELD();
    }

    vSemaphoreDelete(stopped_semaphore_);
    stopped_semaphore_ = nullptr;
    task_handle_ = nullptr;
    return ESP_OK;
}

bool DtlsServer::broadcast_telemetry(
    const mavlink_message_t& message) noexcept
{
    if (!running() || telemetry_queue_ == nullptr) {
        return false;
    }
    TelemetryCommand command{};
    command.type = TelemetryType::Broadcast;
    command.message = message;
    return xQueueSend(telemetry_queue_, &command, 0U) == pdTRUE;
}

bool DtlsServer::send_telemetry_to_peer(
    const std::uint32_t peer_id,
    const mavlink_message_t& message) noexcept
{
    if (!running() || telemetry_queue_ == nullptr || peer_id == 0U) {
        return false;
    }
    TelemetryCommand command{};
    command.type = TelemetryType::ToPeer;
    command.peer_id = peer_id;
    command.message = message;
    return xQueueSend(telemetry_queue_, &command, 0U) == pdTRUE;
}

void DtlsServer::copy_credentials(
    const WifiCredentialsView& credentials) noexcept
{
    ssid_length_ = credentials.ssid_length;
    std::memcpy(ssid_.data(), credentials.ssid, ssid_length_);
    psk_length_ = credentials.passphrase_length;
    std::memcpy(psk_.data(), credentials.passphrase, psk_length_);

    std::memcpy(psk_identity_.data(), kPskIdentityPrefix,
                kPskIdentityPrefixLength);
    std::memcpy(psk_identity_.data() + kPskIdentityPrefixLength,
                credentials.device_id, credentials.device_id_length);
    psk_identity_length_ =
        kPskIdentityPrefixLength + credentials.device_id_length;
}

void DtlsServer::wipe_credentials() noexcept
{
    secure_zero(ssid_.data(), ssid_.size());
    secure_zero(psk_.data(), psk_.size());
    secure_zero(psk_identity_.data(), psk_identity_.size());
    ssid_length_ = 0U;
    psk_length_ = 0U;
    psk_identity_length_ = 0U;
}

esp_err_t DtlsServer::initialize_mbedtls() noexcept
{
    mbedtls_entropy_init(&entropy_);
    mbedtls_ctr_drbg_init(&ctr_drbg_);
    mbedtls_ssl_cookie_init(&cookie_);
    mbedtls_ssl_config_init(&ssl_config_);
    ssl_initialized_ = true;

    static constexpr unsigned char personalization[] =
        "Shahbaz-ESP32S3-DTLS12";
    int result = mbedtls_ctr_drbg_seed(
        &ctr_drbg_, mbedtls_entropy_func, &entropy_,
        personalization, sizeof(personalization) - 1U);
    if (result != 0) {
        ESP_LOGE(kTag, "Mbed TLS DRBG initialization failed: -0x%x",
                 static_cast<unsigned>(-result));
        return ESP_FAIL;
    }

    result = mbedtls_ssl_cookie_setup(
        &cookie_, mbedtls_ctr_drbg_random, &ctr_drbg_);
    if (result != 0) {
        ESP_LOGE(kTag, "DTLS cookie initialization failed: -0x%x",
                 static_cast<unsigned>(-result));
        return ESP_FAIL;
    }

    result = mbedtls_ssl_config_defaults(
        &ssl_config_, MBEDTLS_SSL_IS_SERVER,
        MBEDTLS_SSL_TRANSPORT_DATAGRAM, MBEDTLS_SSL_PRESET_DEFAULT);
    if (result != 0) {
        ESP_LOGE(kTag, "Mbed TLS config initialization failed: -0x%x",
                 static_cast<unsigned>(-result));
        return ESP_FAIL;
    }

    static constexpr int ciphersuites[] = {
        MBEDTLS_TLS_DHE_PSK_WITH_AES_128_GCM_SHA256, 0
    };
    mbedtls_ssl_conf_rng(&ssl_config_, mbedtls_ctr_drbg_random, &ctr_drbg_);
    mbedtls_ssl_conf_min_tls_version(
        &ssl_config_, MBEDTLS_SSL_VERSION_TLS1_2);
    mbedtls_ssl_conf_max_tls_version(
        &ssl_config_, MBEDTLS_SSL_VERSION_TLS1_2);
    mbedtls_ssl_conf_ciphersuites(&ssl_config_, ciphersuites);

    // RFC 3526 group 14 (2048-bit MODP), fixed on both sides of this link.
    static constexpr unsigned char dh_p[] =
        MBEDTLS_DHM_RFC3526_MODP_2048_P_BIN;
    static constexpr unsigned char dh_g[] =
        MBEDTLS_DHM_RFC3526_MODP_2048_G_BIN;
    result = mbedtls_ssl_conf_dh_param_bin(
        &ssl_config_, dh_p, sizeof(dh_p), dh_g, sizeof(dh_g));
    if (result != 0) {
        ESP_LOGE(kTag, "DHE group configuration failed: -0x%x",
                 static_cast<unsigned>(-result));
        return ESP_FAIL;
    }

    mbedtls_ssl_conf_dtls_anti_replay(
        &ssl_config_, MBEDTLS_SSL_ANTI_REPLAY_ENABLED);
    mbedtls_ssl_conf_handshake_timeout(&ssl_config_, 1000U, 8000U);
    mbedtls_ssl_conf_dtls_cookies(
        &ssl_config_, mbedtls_ssl_cookie_write,
        mbedtls_ssl_cookie_check, &cookie_);
    mbedtls_ssl_conf_psk_cb(
        &ssl_config_, &DtlsServer::psk_callback, this);

    return ESP_OK;
}

esp_err_t DtlsServer::initialize_network() noexcept
{
    esp_err_t result = esp_netif_init();
    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
        return result;
    }

    result = esp_event_loop_create_default();
    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
        return result;
    }

    ap_netif_ = esp_netif_create_default_wifi_ap();
    if (ap_netif_ == nullptr) {
        return ESP_FAIL;
    }

    wifi_init_config_t wifi_init = WIFI_INIT_CONFIG_DEFAULT();
    result = esp_wifi_init(&wifi_init);
    if (result != ESP_OK) {
        return result;
    }
    wifi_initialized_ = true;

    result = esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID,
        &DtlsServer::wifi_event_handler, this, &wifi_event_instance_);
    if (result != ESP_OK) {
        return result;
    }

    result = esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_AP_STAIPASSIGNED,
        &DtlsServer::ip_event_handler, this, &ip_event_instance_);
    if (result != ESP_OK) {
        return result;
    }

    socket_fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket_fd_ < 0) {
        ESP_LOGE(kTag, "UDP socket creation failed: errno=%d", errno);
        return ESP_FAIL;
    }

    const int flags = fcntl(socket_fd_, F_GETFL, 0);
    if (flags < 0 || fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
        ESP_LOGE(kTag, "UDP socket nonblocking setup failed: errno=%d", errno);
        return ESP_FAIL;
    }

    const int receive_buffer_bytes = 8192;
    (void)setsockopt(socket_fd_, SOL_SOCKET, SO_RCVBUF,
                     &receive_buffer_bytes, sizeof(receive_buffer_bytes));

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(udp_port_);
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(socket_fd_, reinterpret_cast<const sockaddr*>(&local),
             sizeof(local)) != 0) {
        ESP_LOGE(kTag, "UDP bind failed: errno=%d", errno);
        return ESP_FAIL;
    }

    result = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (result != ESP_OK) {
        return result;
    }
    result = esp_wifi_set_mode(WIFI_MODE_AP);
    if (result != ESP_OK) {
        return result;
    }

    wifi_config_t ap_config{};
    std::memcpy(ap_config.ap.ssid, ssid_.data(), ssid_length_);
    ap_config.ap.ssid_len = static_cast<std::uint8_t>(ssid_length_);
    std::memcpy(ap_config.ap.password, psk_.data(), psk_length_);
    ap_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap_config.ap.channel = 1U;
    ap_config.ap.max_connection = static_cast<std::uint8_t>(kMaxStations);
    ap_config.ap.ssid_hidden = 0U;
    ap_config.ap.pmf_cfg.capable = true;
    ap_config.ap.pmf_cfg.required = false;

    result = esp_wifi_set_config(WIFI_IF_AP, &ap_config);
    if (result != ESP_OK) {
        secure_zero(&ap_config, sizeof(ap_config));
        return result;
    }
    secure_zero(&ap_config, sizeof(ap_config));

    result = esp_wifi_start();
    if (result != ESP_OK) {
        return result;
    }
    return ESP_OK;
}

void DtlsServer::cleanup_network() noexcept
{
    if (wifi_event_instance_ != nullptr) {
        (void)esp_event_handler_instance_unregister(
            WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_instance_);
        wifi_event_instance_ = nullptr;
    }
    if (ip_event_instance_ != nullptr) {
        (void)esp_event_handler_instance_unregister(
            IP_EVENT, IP_EVENT_AP_STAIPASSIGNED, ip_event_instance_);
        ip_event_instance_ = nullptr;
    }

    if (wifi_initialized_) {
        (void)esp_wifi_stop();
        (void)esp_wifi_deinit();
        wifi_initialized_ = false;
    }
    if (socket_fd_ >= 0) {
        (void)close(socket_fd_);
        socket_fd_ = -1;
    }
    if (ap_netif_ != nullptr) {
        esp_netif_destroy_default_wifi(ap_netif_);
        ap_netif_ = nullptr;
    }
    secure_zero(stations_.data(), sizeof(stations_));
}

void DtlsServer::cleanup_queues() noexcept
{
    if (network_event_queue_ != nullptr) {
        vQueueDelete(network_event_queue_);
        network_event_queue_ = nullptr;
    }
    if (telemetry_queue_ != nullptr) {
        vQueueDelete(telemetry_queue_);
        telemetry_queue_ = nullptr;
    }
}

void DtlsServer::cleanup_mbedtls() noexcept
{
    for (auto& peer : peers_) {
        free_peer_context(peer);
        peer = Peer{};
    }
    if (ssl_initialized_) {
        mbedtls_ssl_config_free(&ssl_config_);
        mbedtls_ssl_cookie_free(&cookie_);
        mbedtls_ctr_drbg_free(&ctr_drbg_);
        mbedtls_entropy_free(&entropy_);
        ssl_initialized_ = false;
    }
    wipe_credentials();
}

void DtlsServer::task_entry(void* context) noexcept
{
    auto* self = static_cast<DtlsServer*>(context);
    if (self != nullptr) {
        self->run();
    }
    vTaskDelete(nullptr);
}

void DtlsServer::wifi_event_handler(
    void* context, const esp_event_base_t event_base,
    const std::int32_t event_id, void* event_data) noexcept
{
    auto* self = static_cast<DtlsServer*>(context);
    if (self == nullptr || event_base != WIFI_EVENT ||
        self->network_event_queue_ == nullptr || event_data == nullptr) {
        return;
    }

    NetworkEvent event{};
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        const auto* station =
            static_cast<const wifi_event_ap_staconnected_t*>(event_data);
        event.type = NetworkEventType::StationConnected;
        std::memcpy(event.mac.data(), station->mac, event.mac.size());
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        const auto* station =
            static_cast<const wifi_event_ap_stadisconnected_t*>(event_data);
        event.type = NetworkEventType::StationDisconnected;
        std::memcpy(event.mac.data(), station->mac, event.mac.size());
    } else {
        return;
    }
    (void)xQueueSend(self->network_event_queue_, &event, 0U);
}

void DtlsServer::ip_event_handler(
    void* context, const esp_event_base_t event_base,
    const std::int32_t event_id, void* event_data) noexcept
{
    auto* self = static_cast<DtlsServer*>(context);
    if (self == nullptr || event_base != IP_EVENT ||
        event_id != IP_EVENT_AP_STAIPASSIGNED ||
        self->network_event_queue_ == nullptr || event_data == nullptr) {
        return;
    }

    const auto* assigned =
        static_cast<const ip_event_ap_staipassigned_t*>(event_data);
    NetworkEvent event{};
    event.type = NetworkEventType::StationIpAssigned;
    event.ipv4_be = assigned->ip.addr;
    std::memcpy(event.mac.data(), assigned->mac, event.mac.size());
    (void)xQueueSend(self->network_event_queue_, &event, 0U);
}

int DtlsServer::psk_callback(
    void* context, mbedtls_ssl_context* ssl,
    const unsigned char* identity,
    const std::size_t identity_length) noexcept
{
    auto* self = static_cast<DtlsServer*>(context);
    if (self == nullptr || ssl == nullptr || identity == nullptr ||
        identity_length != self->psk_identity_length_ ||
        self->psk_length_ < 32U) {
        return MBEDTLS_ERR_SSL_BAD_INPUT_DATA;
    }

    unsigned char difference = 0U;
    for (std::size_t i = 0U; i < identity_length; ++i) {
        difference = static_cast<unsigned char>(
            difference | (identity[i] ^ self->psk_identity_[i]));
    }
    if (difference != 0U) {
        return MBEDTLS_ERR_SSL_BAD_INPUT_DATA;
    }
    return mbedtls_ssl_set_hs_psk(ssl, self->psk_.data(), self->psk_length_);
}

int DtlsServer::bio_send(
    void* context, const unsigned char* bytes,
    const std::size_t length) noexcept
{
    auto* peer = static_cast<Peer*>(context);
    if (peer == nullptr || peer->owner == nullptr || bytes == nullptr ||
        length == 0U || length > static_cast<std::size_t>(INT_MAX)) {
        return MBEDTLS_ERR_SSL_BAD_INPUT_DATA;
    }
    const ssize_t sent = sendto(
        peer->owner->socket_fd_, bytes, length, 0,
        reinterpret_cast<const sockaddr*>(&peer->endpoint),
        sizeof(peer->endpoint));
    if (sent == static_cast<ssize_t>(length)) {
        return static_cast<int>(sent);
    }
    if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
        return MBEDTLS_ERR_SSL_WANT_WRITE;
    }
    return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
}

int DtlsServer::bio_receive(
    void* context, unsigned char* bytes, const std::size_t length) noexcept
{
    auto* peer = static_cast<Peer*>(context);
    if (peer == nullptr || bytes == nullptr || peer->rx_count == 0U) {
        return MBEDTLS_ERR_SSL_WANT_READ;
    }

    Datagram& datagram = peer->rx_queue[peer->rx_head];
    if (datagram.length == 0U || length < datagram.length) {
        datagram = Datagram{};
        peer->rx_head = (peer->rx_head + 1U) % kRxDatagramQueueDepth;
        --peer->rx_count;
        return MBEDTLS_ERR_SSL_BUFFER_TOO_SMALL;
    }

    std::memcpy(bytes, datagram.bytes.data(), datagram.length);
    peer->last_datagram_received_at_us = datagram.received_at_us;
    const int received = static_cast<int>(datagram.length);
    datagram = Datagram{};
    peer->rx_head = (peer->rx_head + 1U) % kRxDatagramQueueDepth;
    --peer->rx_count;
    return received;
}

void DtlsServer::timer_set(
    void* context, const std::uint32_t intermediate_ms,
    const std::uint32_t final_ms) noexcept
{
    auto* timer = static_cast<DtlsTimer*>(context);
    if (timer == nullptr) {
        return;
    }
    if (final_ms == 0U) {
        timer->active = false;
        timer->started_at_us = 0U;
        timer->intermediate_ms = 0U;
        timer->final_ms = 0U;
        return;
    }
    timer->started_at_us = shahbaz::platform::hrt_absolute_time();
    timer->intermediate_ms = intermediate_ms;
    timer->final_ms = final_ms;
    timer->active = true;
}

int DtlsServer::timer_get(void* context) noexcept
{
    const auto* timer = static_cast<const DtlsTimer*>(context);
    if (timer == nullptr || !timer->active) {
        return -1;
    }
    const std::uint64_t elapsed_us =
        shahbaz::platform::hrt_absolute_time() - timer->started_at_us;
    if (elapsed_us >= static_cast<std::uint64_t>(timer->final_ms) * 1000ULL) {
        return 2;
    }
    if (elapsed_us >=
        static_cast<std::uint64_t>(timer->intermediate_ms) * 1000ULL) {
        return 1;
    }
    return 0;
}

bool DtlsServer::publish_manual_control(
    void* context, const msg::ManualControlInput& input) noexcept
{
    auto* self = static_cast<DtlsServer*>(context);
    return self != nullptr &&
        self->app_callbacks_.publish_manual_control != nullptr &&
        self->app_callbacks_.publish_manual_control(
            self->app_callbacks_.context, input);
}

bool DtlsServer::publish_vehicle_command(
    void* context, const msg::VehicleCommand& command) noexcept
{
    auto* self = static_cast<DtlsServer*>(context);
    return self != nullptr &&
        self->app_callbacks_.publish_vehicle_command != nullptr &&
        self->app_callbacks_.publish_vehicle_command(
            self->app_callbacks_.context, command);
}

void DtlsServer::send_mavlink(
    void* context, const std::uint32_t peer_id,
    const mavlink_message_t& message) noexcept
{
    auto* self = static_cast<DtlsServer*>(context);
    if (self != nullptr) {
        (void)self->enqueue_tx(peer_id, message);
    }
}

void DtlsServer::publish_link_status(
    void* context, const std::uint32_t peer_id,
    const msg::LinkStatus& status) noexcept
{
    auto* self = static_cast<DtlsServer*>(context);
    if (self != nullptr &&
        self->app_callbacks_.publish_link_status != nullptr) {
        self->app_callbacks_.publish_link_status(
            self->app_callbacks_.context, peer_id, status);
    }
}

bool DtlsServer::reset_peer_handshake(Peer& peer) noexcept
{
    const int reset_result = mbedtls_ssl_session_reset(&peer.ssl);
    if (reset_result != 0) {
        ESP_LOGE(kTag, "DTLS session reset failed: -0x%x",
                 static_cast<unsigned>(-reset_result));
        return false;
    }

    std::array<unsigned char, 6U> transport_id{};
    std::memcpy(transport_id.data(), &peer.endpoint.sin_addr.s_addr, 4U);
    std::memcpy(transport_id.data() + 4U, &peer.endpoint.sin_port, 2U);
    const int id_result = mbedtls_ssl_set_client_transport_id(
        &peer.ssl, transport_id.data(), transport_id.size());
    if (id_result != 0) {
        ESP_LOGE(kTag, "DTLS transport identity setup failed: -0x%x",
                 static_cast<unsigned>(-id_result));
        return false;
    }

    mbedtls_ssl_set_bio(
        &peer.ssl, &peer, &DtlsServer::bio_send,
        &DtlsServer::bio_receive, nullptr);
    mbedtls_ssl_set_timer_cb(
        &peer.ssl, &peer.timer, &DtlsServer::timer_set,
        &DtlsServer::timer_get);
    mbedtls_ssl_set_mtu(&peer.ssl, kPathMtuBytes);
    return true;
}

bool DtlsServer::begin_peer(
    Peer& peer, const sockaddr_in& endpoint,
    const Station& station, const std::uint64_t now_us) noexcept
{
    peer = Peer{};
    peer.owner = this;
    peer.endpoint = endpoint;
    peer.station_mac = station.mac;
    peer.created_at_us = now_us;
    peer.last_activity_us = now_us;
    peer.session_id = next_session_id_++;
    if (peer.session_id == 0U) {
        peer.session_id = next_session_id_++;
    }
    peer.used = true;

    mbedtls_ssl_init(&peer.ssl);
    peer.ssl_initialized = true;
    const int setup_result = mbedtls_ssl_setup(&peer.ssl, &ssl_config_);
    if (setup_result != 0 || !reset_peer_handshake(peer)) {
        free_peer_context(peer);
        peer = Peer{};
        return false;
    }
    return true;
}

bool DtlsServer::enqueue_rx(
    Peer& peer, const std::uint8_t* bytes,
    const std::size_t length,
    const std::uint64_t received_at_us) noexcept
{
    if (bytes == nullptr || length == 0U ||
        length > kMaxUdpDatagramBytes || received_at_us == 0U) {
        return false;
    }
    if (peer.rx_count >= kRxDatagramQueueDepth) {
        ++peer.rx_queue_drops;
        ESP_LOGW(kTag, "DTLS RX queue overflow: peer=%lu drops=%lu",
                 static_cast<unsigned long>(peer.session_id),
                 static_cast<unsigned long>(peer.rx_queue_drops));
        return false;
    }
    const std::size_t index =
        (peer.rx_head + peer.rx_count) % kRxDatagramQueueDepth;
    Datagram& datagram = peer.rx_queue[index];
    std::memcpy(datagram.bytes.data(), bytes, length);
    datagram.received_at_us = received_at_us;
    datagram.length = static_cast<std::uint16_t>(length);
    ++peer.rx_count;
    return true;
}

bool DtlsServer::enqueue_tx(
    const std::uint32_t peer_id,
    const mavlink_message_t& message) noexcept
{
    Peer* peer = find_peer(peer_id);
    if (peer == nullptr || !peer->authenticated) {
        return false;
    }
    if (peer->tx_count >= kTxDatagramQueueDepth) {
        ++peer->tx_queue_drops;
        ESP_LOGW(kTag, "DTLS TX queue overflow: peer=%lu drops=%lu",
                 static_cast<unsigned long>(peer->session_id),
                 static_cast<unsigned long>(peer->tx_queue_drops));
        return false;
    }

    const std::size_t index =
        (peer->tx_head + peer->tx_count) % kTxDatagramQueueDepth;
    TxDatagram& datagram = peer->tx_queue[index];
    const std::uint16_t length = mavlink_msg_to_send_buffer(
        datagram.bytes.data(), &message);
    if (length == 0U || length > datagram.bytes.size()) {
        return false;
    }
    datagram.length = length;
    ++peer->tx_count;
    return true;
}

DtlsServer::Peer* DtlsServer::find_peer(
    const sockaddr_in& endpoint) noexcept
{
    for (auto& peer : peers_) {
        if (peer.used && same_endpoint(peer.endpoint, endpoint)) {
            return &peer;
        }
    }
    return nullptr;
}

DtlsServer::Peer* DtlsServer::find_peer(
    const std::uint32_t peer_id) noexcept
{
    for (auto& peer : peers_) {
        if (peer.used && peer.session_id == peer_id) {
            return &peer;
        }
    }
    return nullptr;
}

DtlsServer::Station* DtlsServer::find_station_by_ip(
    const std::uint32_t ipv4_be) noexcept
{
    for (auto& station : stations_) {
        if (station.connected && station.has_ip &&
            station.ipv4_be == ipv4_be) {
            return &station;
        }
    }
    return nullptr;
}

DtlsServer::Station* DtlsServer::find_station_by_mac(
    const std::uint8_t mac[6]) noexcept
{
    for (auto& station : stations_) {
        if (station.connected && same_mac(station.mac.data(), mac)) {
            return &station;
        }
    }
    return nullptr;
}

DtlsServer::Peer* DtlsServer::allocate_peer() noexcept
{
    for (auto& peer : peers_) {
        if (!peer.used) {
            return &peer;
        }
    }
    return nullptr;
}

bool DtlsServer::station_has_peer(const std::uint8_t mac[6]) const noexcept
{
    for (const auto& peer : peers_) {
        if (peer.used && same_mac(peer.station_mac.data(), mac)) {
            return true;
        }
    }
    return false;
}

bool DtlsServer::read_station_rssi(
    const std::uint8_t mac[6], std::int8_t& rssi_dbm) const noexcept
{
    wifi_sta_list_t stations{};
    if (esp_wifi_ap_get_sta_list(&stations) != ESP_OK ||
        stations.num < 0) {
        return false;
    }
    const std::size_t count = std::min(
        static_cast<std::size_t>(stations.num),
        static_cast<std::size_t>(ESP_WIFI_MAX_CONN_NUM));
    for (std::size_t i = 0U; i < count; ++i) {
        if (same_mac(stations.sta[i].mac, mac)) {
            rssi_dbm = stations.sta[i].rssi;
            return true;
        }
    }
    return false;
}

void DtlsServer::free_peer_context(Peer& peer) noexcept
{
    if (peer.ssl_initialized) {
        mbedtls_ssl_free(&peer.ssl);
        peer.ssl_initialized = false;
    }
}

void DtlsServer::drain_rx_queue(Peer& peer) noexcept
{
    for (auto& datagram : peer.rx_queue) {
        secure_zero(datagram.bytes.data(), datagram.bytes.size());
        datagram.received_at_us = 0U;
        datagram.length = 0U;
    }
    peer.rx_head = 0U;
    peer.rx_count = 0U;
}

void DtlsServer::close_peer(
    Peer& peer, const std::uint64_t now_us) noexcept
{
    if (!peer.used) {
        return;
    }
    if (peer.authenticated) {
        if (peer.ssl_initialized) {
            // Best-effort authenticated DTLS close alert before destroying
            // the record layer. Retry once if the non-blocking UDP socket is
            // temporarily unable to accept the small alert datagram.
            int close_result = mbedtls_ssl_close_notify(&peer.ssl);
            if (close_result == MBEDTLS_ERR_SSL_WANT_WRITE) {
                close_result = mbedtls_ssl_close_notify(&peer.ssl);
            }
            if (close_result != 0) {
                ESP_LOGD(kTag, "DTLS close_notify not delivered: -0x%x",
                         static_cast<unsigned>(-close_result));
            }
        }
        wifi_link_.transport_closed(
            peer.session_id, now_us == 0U
                ? shahbaz::platform::hrt_absolute_time() : now_us,
            wifi_callbacks_);
    }
    free_peer_context(peer);
    drain_rx_queue(peer);
    secure_zero(peer.tx_queue.data(), sizeof(peer.tx_queue));
    peer = Peer{};
}

void DtlsServer::process_network_events() noexcept
{
    if (network_event_queue_ == nullptr) {
        return;
    }
    NetworkEvent event{};
    while (xQueueReceive(network_event_queue_, &event, 0U) == pdTRUE) {
        if (event.type == NetworkEventType::StationConnected) {
            const std::uint64_t now_us =
                shahbaz::platform::hrt_absolute_time();
            for (auto& peer : peers_) {
                if (peer.used &&
                    same_mac(peer.station_mac.data(), event.mac.data())) {
                    close_peer(peer, now_us);
                }
            }
            Station* station = find_station_by_mac(event.mac.data());
            if (station == nullptr) {
                for (auto& candidate : stations_) {
                    if (!candidate.connected) {
                        station = &candidate;
                        break;
                    }
                }
            }
            if (station != nullptr) {
                station->mac = event.mac;
                station->ipv4_be = 0U;
                station->connected = true;
                station->has_ip = false;
            }
        } else if (event.type == NetworkEventType::StationIpAssigned) {
            Station* station = find_station_by_mac(event.mac.data());
            if (station == nullptr) {
                for (auto& candidate : stations_) {
                    if (!candidate.connected) {
                        station = &candidate;
                        break;
                    }
                }
            }
            if (station != nullptr) {
                if (station->has_ip &&
                    station->ipv4_be != event.ipv4_be) {
                    const std::uint64_t now_us =
                        shahbaz::platform::hrt_absolute_time();
                    for (auto& peer : peers_) {
                        if (peer.used &&
                            same_mac(peer.station_mac.data(),
                                     event.mac.data())) {
                            close_peer(peer, now_us);
                        }
                    }
                }
                station->mac = event.mac;
                station->ipv4_be = event.ipv4_be;
                station->connected = true;
                station->has_ip = true;
            }
        } else {
            const std::uint64_t now_us =
                shahbaz::platform::hrt_absolute_time();
            for (auto& peer : peers_) {
                if (peer.used &&
                    same_mac(peer.station_mac.data(), event.mac.data())) {
                    close_peer(peer, now_us);
                }
            }
            if (Station* station = find_station_by_mac(event.mac.data());
                station != nullptr) {
                *station = Station{};
            }
        }
        event = NetworkEvent{};
    }
}

void DtlsServer::receive_udp_datagrams() noexcept
{
    if (socket_fd_ < 0) {
        return;
    }

    for (std::uint32_t attempt = 0U;
         attempt < kSocketReceiveBurst; ++attempt) {
        std::array<std::uint8_t, kMaxUdpDatagramBytes + 1U> buffer{};
        sockaddr_in remote{};
        socklen_t remote_length = sizeof(remote);
        const ssize_t received = recvfrom(
            socket_fd_, buffer.data(), buffer.size(), 0,
            reinterpret_cast<sockaddr*>(&remote), &remote_length);
        if (received < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                break;
            }
            ESP_LOGW(kTag, "UDP receive error: errno=%d", errno);
            break;
        }
        if (received == 0 ||
            static_cast<std::size_t>(received) > kMaxUdpDatagramBytes ||
            remote.sin_family != AF_INET) {
            continue;
        }

        Station* station = find_station_by_ip(remote.sin_addr.s_addr);
        if (station == nullptr) {
            continue;
        }

        Peer* peer = find_peer(remote);
        if (peer == nullptr) {
            // A station may have one endpoint-bound DTLS session at a time.
            // Port rebinding requires a fresh Wi-Fi association/session.
            if (station_has_peer(station->mac.data())) {
                continue;
            }
            peer = allocate_peer();
            if (peer == nullptr ||
                !begin_peer(*peer, remote, *station,
                            shahbaz::platform::hrt_absolute_time())) {
                continue;
            }
        }
        const std::uint64_t received_at_us =
            shahbaz::platform::hrt_absolute_time();
        (void)enqueue_rx(*peer, buffer.data(),
                         static_cast<std::size_t>(received),
                         received_at_us);
    }
}

void DtlsServer::process_telemetry_commands() noexcept
{
    if (telemetry_queue_ == nullptr) {
        return;
    }
    TelemetryCommand command{};
    const std::uint64_t now_us =
        shahbaz::platform::hrt_absolute_time();
    while (xQueueReceive(telemetry_queue_, &command, 0U) == pdTRUE) {
        if (command.type == TelemetryType::Broadcast) {
            (void)wifi_link_.broadcast_telemetry(
                command.message, now_us, wifi_callbacks_);
        } else if (command.peer_id != 0U) {
            const shahbaz::modules::wifi_link::DtlsPeerSession token{
                command.peer_id};
            (void)wifi_link_.send_telemetry_to_peer(
                token, command.message, now_us, wifi_callbacks_);
        }
        command = TelemetryCommand{};
    }
}

void DtlsServer::flush_peer_tx(Peer& peer) noexcept
{
    if (!peer.authenticated || peer.tx_count == 0U) {
        return;
    }
    TxDatagram& datagram = peer.tx_queue[peer.tx_head];
    const int result = mbedtls_ssl_write(
        &peer.ssl, datagram.bytes.data(), datagram.length);
    if (result == static_cast<int>(datagram.length)) {
        secure_zero(datagram.bytes.data(), datagram.bytes.size());
        datagram.length = 0U;
        peer.tx_head = (peer.tx_head + 1U) % kTxDatagramQueueDepth;
        --peer.tx_count;
    } else if (!is_retryable_ssl_error(result)) {
        ESP_LOGW(kTag, "DTLS write failed; closing peer -0x%x",
                 static_cast<unsigned>(-result));
        close_peer(peer, shahbaz::platform::hrt_absolute_time());
    }
}

void DtlsServer::process_peer(
    Peer& peer, const std::uint64_t now_us) noexcept
{
    if (!peer.used) {
        return;
    }
    if (!peer.authenticated) {
        if (now_us - peer.created_at_us > kHandshakeTimeoutUs) {
            close_peer(peer, now_us);
            return;
        }
        const int result = mbedtls_ssl_handshake(&peer.ssl);
        if (result == MBEDTLS_ERR_SSL_HELLO_VERIFY_REQUIRED) {
            // Cookie verification is stateless: release the temporary SSL
            // context after sending HelloVerifyRequest. The retried
            // ClientHello will be checked against the shared cookie context
            // before a persistent DTLS peer slot is retained.
            close_peer(peer, now_us);
            return;
        }
        if (is_retryable_ssl_error(result)) {
            return;
        }
        if (result != 0 ||
            mbedtls_ssl_get_version_number(&peer.ssl) !=
                MBEDTLS_SSL_VERSION_TLS1_2 ||
            mbedtls_ssl_get_ciphersuite_id_from_ssl(&peer.ssl) !=
                MBEDTLS_TLS_DHE_PSK_WITH_AES_128_GCM_SHA256) {
            ESP_LOGW(kTag, "DTLS handshake rejected: result=-0x%x",
                     static_cast<unsigned>(-result));
            close_peer(peer, now_us);
            return;
        }
        peer.authenticated = true;
        peer.last_activity_us = now_us;
        ESP_LOGI(kTag, "Authenticated DTLS 1.2 peer id=%lu",
                 static_cast<unsigned long>(peer.session_id));
    } else {
        for (std::size_t attempt = 0U;
             attempt < kRxDatagramQueueDepth; ++attempt) {
            std::array<std::uint8_t, kMaxUdpDatagramBytes> plaintext{};
            const int received = mbedtls_ssl_read(
                &peer.ssl, plaintext.data(), plaintext.size());
            if (received > 0) {
                const std::int8_t rssi = peer.rssi_dbm;
                const bool rssi_valid = peer.rssi_valid;
                const std::uint64_t received_at_us =
                    peer.last_datagram_received_at_us != 0U &&
                    peer.last_datagram_received_at_us <= now_us
                        ? peer.last_datagram_received_at_us : now_us;
                const shahbaz::modules::wifi_link::DtlsPeerSession token{
                    peer.session_id};
                (void)wifi_link_.receive_with_rssi_sample(
                    token, rssi, rssi_valid, peer.last_rssi_sample_us,
                    plaintext.data(), static_cast<std::size_t>(received),
                    received_at_us, wifi_callbacks_);
                peer.last_activity_us = received_at_us;
                secure_zero(plaintext.data(), plaintext.size());
                continue;
            }
            secure_zero(plaintext.data(), plaintext.size());
            if (is_retryable_ssl_error(received)) {
                break;
            }
            ESP_LOGW(kTag, "DTLS read failed; closing peer -0x%x",
                     static_cast<unsigned>(-received));
            close_peer(peer, now_us);
            return;
        }

        if (peer.last_rssi_sample_us == 0U ||
            now_us - peer.last_rssi_sample_us >= kRssiSamplePeriodUs) {
            std::int8_t rssi = 0;
            peer.rssi_valid = read_station_rssi(
                peer.station_mac.data(), rssi);
            if (peer.rssi_valid) {
                peer.rssi_dbm = rssi;
            }
            peer.last_rssi_sample_us = now_us;
        }
        if (now_us - peer.last_activity_us > kPeerIdleTimeoutUs) {
            close_peer(peer, now_us);
            return;
        }
        flush_peer_tx(peer);
    }
}

void DtlsServer::process_peers(const std::uint64_t now_us) noexcept
{
    for (auto& peer : peers_) {
        process_peer(peer, now_us);
    }
}

void DtlsServer::run() noexcept
{
    wifi_callbacks_.context = this;
    wifi_callbacks_.publish_manual_control =
        &DtlsServer::publish_manual_control;
    wifi_callbacks_.publish_vehicle_command =
        &DtlsServer::publish_vehicle_command;
    wifi_callbacks_.send_mavlink = &DtlsServer::send_mavlink;
    wifi_callbacks_.publish_link_status =
        &DtlsServer::publish_link_status;

    std::uint64_t last_link_tick_us = 0U;
    while (!stop_requested_.load(std::memory_order_acquire)) {
        process_network_events();
        receive_udp_datagrams();
        const std::uint64_t now_us =
            shahbaz::platform::hrt_absolute_time();
        process_peers(now_us);
        process_telemetry_commands();

        if (last_link_tick_us == 0U ||
            now_us - last_link_tick_us >= kLinkTickPeriodUs) {
            wifi_link_.tick(now_us, wifi_callbacks_);
            last_link_tick_us = now_us;
        }
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10U));
    }

    const std::uint64_t now_us = shahbaz::platform::hrt_absolute_time();
    for (auto& peer : peers_) {
        close_peer(peer, now_us);
    }
    cleanup_network();
    cleanup_mbedtls();
    if (stopped_semaphore_ != nullptr) {
        (void)xSemaphoreGive(stopped_semaphore_);
    }
    running_.store(false, std::memory_order_release);
}

} // namespace shahbaz::platform::esp32s3
