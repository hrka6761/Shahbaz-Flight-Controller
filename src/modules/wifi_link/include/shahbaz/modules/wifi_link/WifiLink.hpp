/**
 * @file WifiLink.hpp
 * @brief Authenticated single-client UDP protocol, handshake and telemetry codec.
 *
 * The application derives the pairing PSK from the same Wi-Fi passphrase used
 * to join the SoftAP; no second password is requested. Packet authentication
 * uses HMAC-SHA-256 with a per-session key, HKDF-SHA-256 key separation and a
 * 128-bit packet tag. All wire integers are big-endian and fixed-buffer.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

#include "messages.hpp"
#include "shahbaz/platform/random.hpp"
#include "shahbaz/platform/wifi_transport.hpp"

#include "mbedtls/md.h"
#include "mbedtls/pkcs5.h"
#include "mbedtls/version.h"

namespace shahbaz::modules::wifi_link {

constexpr std::size_t kSha256Size = 32U;
constexpr std::size_t kPacketTagSize = 16U;
constexpr std::size_t kPacketCrcSize = 2U;
constexpr std::size_t kMaxPayloadSize = 256U;
constexpr std::size_t kPacketHeaderSize = 18U;
constexpr std::size_t kMaxPacketSize =
    kPacketHeaderSize + kMaxPayloadSize + kPacketCrcSize + kPacketTagSize;
constexpr unsigned int kPskIterations = 100000U;

enum class Status : std::uint8_t {
    Ok,
    Timeout,
    Disconnected,
    BufferTooSmall,
    IoError,
    Unauthenticated,
    NotOwner,
    Replay,
    CrcMismatch,
    Invalid
};

enum class PacketType : std::uint8_t {
    Heartbeat = 1U,
    ManualControl = 2U,
    VehicleCommand = 3U,
    Telemetry = 4U,
    StartControl = 5U,
    StopControl = 6U
};

enum class RssiClass : std::uint8_t { Good, Weak, Critical };

struct RssiThresholds final {
    std::int8_t good_dbm{-60};
    std::int8_t weak_dbm{-75};

    [[nodiscard]] bool valid() const noexcept { return good_dbm > weak_dbm; }
};

[[nodiscard]] inline RssiClass classify_rssi(
    const std::int8_t rssi_dbm, const RssiThresholds thresholds = {}) noexcept
{
    if (rssi_dbm >= thresholds.good_dbm) return RssiClass::Good;
    if (rssi_dbm >= thresholds.weak_dbm) return RssiClass::Weak;
    return RssiClass::Critical;
}

namespace detail {
inline void secure_zero(void* buffer, const std::size_t length) noexcept
{
    volatile std::uint8_t* bytes =
        static_cast<volatile std::uint8_t*>(buffer);
    for (std::size_t i = 0U; i < length; ++i) bytes[i] = 0U;
}

[[nodiscard]] inline bool constant_time_equal(
    const std::uint8_t* lhs, const std::uint8_t* rhs,
    const std::size_t length) noexcept
{
    if (lhs == nullptr || rhs == nullptr) return false;
    std::uint8_t difference = 0U;
    for (std::size_t i = 0U; i < length; ++i) {
        difference = static_cast<std::uint8_t>(difference | (lhs[i] ^ rhs[i]));
    }
    return difference == 0U;
}

inline void put_u16(std::uint8_t* out, const std::uint16_t value) noexcept
{
    out[0] = static_cast<std::uint8_t>(value >> 8U);
    out[1] = static_cast<std::uint8_t>(value);
}
inline void put_u32(std::uint8_t* out, const std::uint32_t value) noexcept
{
    out[0] = static_cast<std::uint8_t>(value >> 24U);
    out[1] = static_cast<std::uint8_t>(value >> 16U);
    out[2] = static_cast<std::uint8_t>(value >> 8U);
    out[3] = static_cast<std::uint8_t>(value);
}
inline void put_u64(std::uint8_t* out, const std::uint64_t value) noexcept
{
    for (std::size_t i = 0U; i < 8U; ++i) {
        out[i] = static_cast<std::uint8_t>(value >> (56U - 8U * i));
    }
}
[[nodiscard]] inline std::uint16_t get_u16(const std::uint8_t* in) noexcept
{
    return static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(in[0]) << 8U) |
        static_cast<std::uint16_t>(in[1]));
}
[[nodiscard]] inline std::uint32_t get_u32(const std::uint8_t* in) noexcept
{
    return (static_cast<std::uint32_t>(in[0]) << 24U) |
           (static_cast<std::uint32_t>(in[1]) << 16U) |
           (static_cast<std::uint32_t>(in[2]) << 8U) |
           static_cast<std::uint32_t>(in[3]);
}
[[nodiscard]] inline std::uint64_t get_u64(const std::uint8_t* in) noexcept
{
    std::uint64_t value = 0U;
    for (std::size_t i = 0U; i < 8U; ++i) {
        value = (value << 8U) | static_cast<std::uint64_t>(in[i]);
    }
    return value;
}

/** @brief CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, xorout 0). */
[[nodiscard]] inline std::uint16_t crc16_ccitt_false(
    const std::uint8_t* data, const std::size_t length) noexcept
{
    if (data == nullptr && length != 0U) return 0U;
    std::uint16_t crc = 0xFFFFU;
    for (std::size_t i = 0U; i < length; ++i) {
        crc = static_cast<std::uint16_t>(
            crc ^ (static_cast<std::uint16_t>(data[i]) << 8U));
        for (std::uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U
                ? static_cast<std::uint16_t>((crc << 1U) ^ 0x1021U)
                : static_cast<std::uint16_t>(crc << 1U);
        }
    }
    return crc;
}
[[nodiscard]] inline bool valid_packet_type(const std::uint8_t raw) noexcept
{
    return raw >= static_cast<std::uint8_t>(PacketType::Heartbeat) &&
           raw <= static_cast<std::uint8_t>(PacketType::StopControl);
}
} // namespace detail

/** @brief Small Mbed TLS-backed SHA-256 primitives; no dynamic buffers. */
class MbedTlsCrypto final {
public:
    [[nodiscard]] static bool hmac_sha256(
        const std::uint8_t* key, const std::size_t key_length,
        const std::uint8_t* data, const std::size_t data_length,
        std::uint8_t output[kSha256Size]) noexcept
    {
        if (key == nullptr || key_length == 0U || data == nullptr ||
            output == nullptr) return false;
        const mbedtls_md_info_t* info =
            mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
        return info != nullptr &&
            mbedtls_md_hmac(info, key, key_length, data, data_length, output) == 0;
    }

    [[nodiscard]] static bool pbkdf2_sha256(
        const std::uint8_t* password, const std::size_t password_length,
        const std::uint8_t* salt, const std::size_t salt_length,
        const unsigned int iterations,
        std::uint8_t output[kSha256Size]) noexcept
    {
        if (password == nullptr || password_length == 0U || salt == nullptr ||
            salt_length == 0U || iterations == 0U || output == nullptr) {
            return false;
        }
#if MBEDTLS_VERSION_NUMBER >= 0x03040000
        return mbedtls_pkcs5_pbkdf2_hmac_ext(
            MBEDTLS_MD_SHA256, password, password_length, salt, salt_length,
            iterations, static_cast<std::uint32_t>(kSha256Size), output) == 0;
#else
        mbedtls_md_context_t context;
        mbedtls_md_init(&context);
        const mbedtls_md_info_t* info =
            mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
        int result = info == nullptr ? -1 : mbedtls_md_setup(&context, info, 1);
        if (result == 0) {
            result = mbedtls_pkcs5_pbkdf2_hmac(
                &context, password, password_length, salt, salt_length,
                iterations, static_cast<std::uint32_t>(kSha256Size), output);
        }
        mbedtls_md_free(&context);
        return result == 0;
#endif
    }

    /** @brief RFC 5869 HKDF-SHA-256, one 32-byte output block. */
    [[nodiscard]] static bool hkdf_sha256(
        const std::uint8_t* input_key, const std::size_t input_key_length,
        const std::uint8_t* salt, const std::size_t salt_length,
        const std::uint8_t* info, const std::size_t info_length,
        std::uint8_t output[kSha256Size]) noexcept
    {
        if (input_key == nullptr || input_key_length == 0U || salt == nullptr ||
            salt_length == 0U || info == nullptr || output == nullptr ||
            info_length > 128U) return false;
        std::array<std::uint8_t, kSha256Size> pseudorandom_key{};
        std::array<std::uint8_t, 129U> expand_input{};
        if (!hmac_sha256(salt, salt_length, input_key, input_key_length,
                         pseudorandom_key.data())) return false;
        std::memcpy(expand_input.data(), info, info_length);
        expand_input[info_length] = 1U;
        const bool ok = hmac_sha256(
            pseudorandom_key.data(), pseudorandom_key.size(),
            expand_input.data(), info_length + 1U, output);
        detail::secure_zero(pseudorandom_key.data(), pseudorandom_key.size());
        detail::secure_zero(expand_input.data(), expand_input.size());
        return ok;
    }
};

/** @brief Derive the application PSK from the existing Wi-Fi passphrase. */
class PairingKey final {
public:
    [[nodiscard]] static bool derive_from_wifi_passphrase(
        const std::uint8_t* passphrase, const std::size_t passphrase_length,
        const std::array<std::uint8_t, 6U>& device_id,
        std::array<std::uint8_t, kSha256Size>& output) noexcept
    {
        // WPA2 passphrases are 8..63 octets. Reusing this credential means the
        // app performs no second password prompt after joining the SoftAP.
        if (passphrase == nullptr || passphrase_length < 8U ||
            passphrase_length > 63U) return false;
        constexpr std::array<std::uint8_t, 15U> label{{
            'S','H','A','H','B','A','Z','-','W','I','F','I','-','V','1'
        }};
        std::array<std::uint8_t, 21U> salt{};
        std::copy(label.begin(), label.end(), salt.begin());
        std::copy(device_id.begin(), device_id.end(), salt.begin() + 15);
        const bool ok = MbedTlsCrypto::pbkdf2_sha256(
            passphrase, passphrase_length, salt.data(), salt.size(),
            kPskIterations, output.data());
        detail::secure_zero(salt.data(), salt.size());
        return ok;
    }
};

struct AuthChallenge final {
    std::array<std::uint8_t, 6U> device_id{};
    std::array<std::uint8_t, 16U> boot_nonce{};
    std::array<std::uint8_t, 16U> server_nonce{};
    std::uint32_t session_id{0U};
};

struct AuthResponse final {
    std::uint32_t client_id{0U};
    std::array<std::uint8_t, 16U> client_nonce{};
    std::array<std::uint8_t, kSha256Size> client_proof{};
};

class SessionManager;
class HmacAuthenticator;

/** @brief Fixed, versioned handshake framing; integers use network byte order. */
class HandshakeCodec final {
public:
    static constexpr std::size_t kChallengeSize = 46U;
    static constexpr std::size_t kResponseSize = 56U;
    static constexpr std::size_t kServerProofSize = 40U;

    [[nodiscard]] static bool encode_challenge(
        const AuthChallenge& value, std::uint8_t* output,
        const std::size_t capacity) noexcept
    {
        if (output == nullptr || capacity < kChallengeSize ||
            value.session_id == 0U) return false;
        output[0] = 0x53U; output[1] = 0x48U; output[2] = 1U; output[3] = 1U;
        std::copy(value.device_id.begin(), value.device_id.end(), output + 4U);
        std::copy(value.boot_nonce.begin(), value.boot_nonce.end(), output + 10U);
        std::copy(value.server_nonce.begin(), value.server_nonce.end(), output + 26U);
        detail::put_u32(output + 42U, value.session_id);
        return true;
    }

    [[nodiscard]] static bool decode_challenge(
        const std::uint8_t* input, const std::size_t length,
        AuthChallenge& output) noexcept
    {
        output = {};
        if (input == nullptr || length != kChallengeSize ||
            input[0] != 0x53U || input[1] != 0x48U ||
            input[2] != 1U || input[3] != 1U) return false;
        std::copy_n(input + 4U, 6U, output.device_id.begin());
        std::copy_n(input + 10U, 16U, output.boot_nonce.begin());
        std::copy_n(input + 26U, 16U, output.server_nonce.begin());
        output.session_id = detail::get_u32(input + 42U);
        return output.session_id != 0U;
    }

    [[nodiscard]] static bool encode_response(
        const AuthResponse& value, std::uint8_t* output,
        const std::size_t capacity) noexcept
    {
        if (output == nullptr || capacity < kResponseSize ||
            value.client_id == 0U) return false;
        output[0] = 0x53U; output[1] = 0x48U; output[2] = 1U; output[3] = 2U;
        detail::put_u32(output + 4U, value.client_id);
        std::copy(value.client_nonce.begin(), value.client_nonce.end(), output + 8U);
        std::copy(value.client_proof.begin(), value.client_proof.end(), output + 24U);
        return true;
    }

    [[nodiscard]] static bool decode_response(
        const std::uint8_t* input, const std::size_t length,
        AuthResponse& output) noexcept
    {
        output = {};
        if (input == nullptr || length != kResponseSize ||
            input[0] != 0x53U || input[1] != 0x48U ||
            input[2] != 1U || input[3] != 2U) return false;
        output.client_id = detail::get_u32(input + 4U);
        std::copy_n(input + 8U, 16U, output.client_nonce.begin());
        std::copy_n(input + 24U, kSha256Size, output.client_proof.begin());
        return output.client_id != 0U;
    }

    [[nodiscard]] static bool encode_server_proof(
        const std::uint32_t session_id,
        const std::array<std::uint8_t, kSha256Size>& proof,
        std::uint8_t* output, const std::size_t capacity) noexcept
    {
        if (output == nullptr || capacity < kServerProofSize ||
            session_id == 0U) return false;
        output[0] = 0x53U; output[1] = 0x48U; output[2] = 1U; output[3] = 3U;
        detail::put_u32(output + 4U, session_id);
        std::copy(proof.begin(), proof.end(), output + 8U);
        return true;
    }

    [[nodiscard]] static bool decode_server_proof(
        const std::uint8_t* input, const std::size_t length,
        std::uint32_t& session_id,
        std::array<std::uint8_t, kSha256Size>& proof) noexcept
    {
        session_id = 0U;
        proof = {};
        if (input == nullptr || length != kServerProofSize ||
            input[0] != 0x53U || input[1] != 0x48U ||
            input[2] != 1U || input[3] != 3U) return false;
        session_id = detail::get_u32(input + 4U);
        std::copy_n(input + 8U, kSha256Size, proof.begin());
        return session_id != 0U;
    }
};

/** @brief Challenge-response handshake; app and FC share the exact transcript. */
class SessionHandshake final {
public:
    [[nodiscard]] static bool create_challenge(
        platform::RandomSource& random,
        const std::array<std::uint8_t, 6U>& device_id,
        AuthChallenge& challenge) noexcept
    {
        challenge = {};
        challenge.device_id = device_id;
        std::array<std::uint8_t, 4U> session_bytes{};
        if (!random.fill(challenge.boot_nonce.data(), challenge.boot_nonce.size()) ||
            !random.fill(challenge.server_nonce.data(), challenge.server_nonce.size()) ||
            !random.fill(session_bytes.data(), session_bytes.size())) {
            detail::secure_zero(&challenge, sizeof(challenge));
            return false;
        }
        challenge.session_id = detail::get_u32(session_bytes.data());
        detail::secure_zero(session_bytes.data(), session_bytes.size());
        if (challenge.session_id == 0U) challenge.session_id = 1U;
        return true;
    }

    [[nodiscard]] static bool build_client_proof(
        const std::array<std::uint8_t, kSha256Size>& pairing_key,
        const AuthChallenge& challenge,
        const std::uint32_t client_id,
        const std::array<std::uint8_t, 16U>& client_nonce,
        std::array<std::uint8_t, kSha256Size>& proof) noexcept
    {
        if (client_id == 0U || challenge.session_id == 0U) return false;
        std::array<std::uint8_t, 96U> message{};
        std::size_t length = 0U;
        if (!build_transcript(challenge, client_id, client_nonce, message, length,
                              "CLIENT-PROOF-V1")) return false;
        const bool ok = MbedTlsCrypto::hmac_sha256(
            pairing_key.data(), pairing_key.size(), message.data(), length,
            proof.data());
        detail::secure_zero(message.data(), message.size());
        return ok;
    }

    [[nodiscard]] static bool verify_client(
        const std::array<std::uint8_t, kSha256Size>& pairing_key,
        const AuthChallenge& challenge,
        const AuthResponse& response,
        std::array<std::uint8_t, kSha256Size>& session_key,
        std::array<std::uint8_t, kSha256Size>& server_proof) noexcept
    {
        session_key.fill(0U);
        server_proof.fill(0U);
        if (response.client_id == 0U || challenge.session_id == 0U) return false;
        std::array<std::uint8_t, 96U> message{};
        std::size_t length = 0U;
        if (!build_transcript(challenge, response.client_id,
                              response.client_nonce, message, length,
                              "CLIENT-PROOF-V1")) return false;
        std::array<std::uint8_t, kSha256Size> expected{};
        if (!MbedTlsCrypto::hmac_sha256(
                pairing_key.data(), pairing_key.size(), message.data(), length,
                expected.data()) ||
            !detail::constant_time_equal(
                expected.data(), response.client_proof.data(), expected.size())) {
            detail::secure_zero(expected.data(), expected.size());
            detail::secure_zero(message.data(), message.size());
            return false;
        }
        detail::secure_zero(expected.data(), expected.size());

        std::array<std::uint8_t, 48U> salt{};
        std::copy(challenge.boot_nonce.begin(), challenge.boot_nonce.end(), salt.begin());
        std::copy(challenge.server_nonce.begin(), challenge.server_nonce.end(), salt.begin() + 16);
        std::copy(response.client_nonce.begin(), response.client_nonce.end(), salt.begin() + 32);

        std::array<std::uint8_t, 30U> info{};
        constexpr std::array<std::uint8_t, 16U> label{{
            'S','H','A','H','B','A','Z','-','S','E','S','S','I','O','N','1'
        }};
        std::copy(label.begin(), label.end(), info.begin());
        std::copy(challenge.device_id.begin(), challenge.device_id.end(), info.begin() + 16);
        detail::put_u32(info.data() + 22U, response.client_id);
        detail::put_u32(info.data() + 26U, challenge.session_id);

        bool ok = MbedTlsCrypto::hkdf_sha256(
            pairing_key.data(), pairing_key.size(), salt.data(), salt.size(),
            info.data(), info.size(), session_key.data());
        if (ok) {
            if (!build_transcript(challenge, response.client_id,
                                  response.client_nonce, message, length,
                                  "SERVER-PROOF-V1")) {
                ok = false;
            } else {
                ok = MbedTlsCrypto::hmac_sha256(
                    session_key.data(), session_key.size(), message.data(), length,
                    server_proof.data());
            }
        }
        detail::secure_zero(message.data(), message.size());
        detail::secure_zero(salt.data(), salt.size());
        detail::secure_zero(info.data(), info.size());
        if (!ok) detail::secure_zero(session_key.data(), session_key.size());
        return ok;
    }

    [[nodiscard]] static bool establish(
        const std::array<std::uint8_t, kSha256Size>& pairing_key,
        const AuthChallenge& challenge, const AuthResponse& response,
        HmacAuthenticator& authenticator,
        std::array<std::uint8_t, kSha256Size>& server_proof) noexcept;

    [[nodiscard]] static bool verify_server(
        const std::array<std::uint8_t, kSha256Size>& session_key,
        const AuthChallenge& challenge,
        const AuthResponse& response,
        const std::array<std::uint8_t, kSha256Size>& server_proof) noexcept
    {
        std::array<std::uint8_t, 96U> message{};
        std::size_t length = 0U;
        if (!build_transcript(challenge, response.client_id,
                              response.client_nonce, message, length,
                              "SERVER-PROOF-V1")) return false;
        std::array<std::uint8_t, kSha256Size> expected{};
        const bool ok = MbedTlsCrypto::hmac_sha256(
            session_key.data(), session_key.size(), message.data(), length,
            expected.data()) &&
            detail::constant_time_equal(
                expected.data(), server_proof.data(), expected.size());
        detail::secure_zero(expected.data(), expected.size());
        detail::secure_zero(message.data(), message.size());
        return ok;
    }

private:
    [[nodiscard]] static bool build_transcript(
        const AuthChallenge& challenge,
        const std::uint32_t client_id,
        const std::array<std::uint8_t, 16U>& client_nonce,
        std::array<std::uint8_t, 96U>& message,
        std::size_t& length,
        const char* proof_label) noexcept
    {
        if (proof_label == nullptr) return false;
        constexpr std::array<std::uint8_t, 16U> protocol{{
            'S','H','A','H','B','A','Z','-','A','U','T','H','-','V','1',0U
        }};
        const std::size_t label_length = std::strlen(proof_label);
        if (label_length > 20U) return false;
        std::copy(protocol.begin(), protocol.end(), message.begin());
        std::copy(challenge.device_id.begin(), challenge.device_id.end(), message.begin() + 16);
        std::copy(challenge.boot_nonce.begin(), challenge.boot_nonce.end(), message.begin() + 22);
        std::copy(challenge.server_nonce.begin(), challenge.server_nonce.end(), message.begin() + 38);
        std::copy(client_nonce.begin(), client_nonce.end(), message.begin() + 54);
        detail::put_u32(message.data() + 70U, client_id);
        detail::put_u32(message.data() + 74U, challenge.session_id);
        std::memmove(message.data() + 78U, proof_label, label_length);
        length = 78U + label_length;
        return true;
    }
};

/** @brief A single active authenticated control owner. */
class SessionManager final {
public:
    /** First authenticated client to request control becomes the sole owner. */
    [[nodiscard]] bool claim_control(
        const std::uint32_t client, const std::uint32_t session) noexcept
    {
        if (client == 0U || session == 0U) return false;
        if (owner_ == 0U) {
            owner_ = client;
            session_ = session;
            return true;
        }
        return owner_ == client && session_ == session;
    }

    void release_control(
        const std::uint32_t client, const std::uint32_t session) noexcept
    {
        if (owner_ == client && session_ == session) {
            owner_ = 0U;
            session_ = 0U;
        }
    }

    [[nodiscard]] bool is_control_owner(
        const std::uint32_t client, const std::uint32_t session) const noexcept
    {
        return owner_ != 0U && owner_ == client && session_ == session;
    }

    [[nodiscard]] std::uint32_t owner() const noexcept { return owner_; }
    [[nodiscard]] std::uint32_t session() const noexcept { return session_; }

private:
    std::uint32_t owner_{0U};
    std::uint32_t session_{0U};
};

/** @brief Authenticator for a negotiated per-session key. */
class HmacAuthenticator final {
public:
    HmacAuthenticator() noexcept = default;
    explicit HmacAuthenticator(
        const std::array<std::uint8_t, kSha256Size>& key) noexcept
    {
        set_key(key);
    }
    ~HmacAuthenticator() { clear(); }

    HmacAuthenticator(const HmacAuthenticator&) = delete;
    HmacAuthenticator& operator=(const HmacAuthenticator&) = delete;

    void set_key(const std::array<std::uint8_t, kSha256Size>& key) noexcept
    {
        key_ = key;
        valid_ = true;
    }
    void clear() noexcept
    {
        detail::secure_zero(key_.data(), key_.size());
        valid_ = false;
    }
    [[nodiscard]] bool valid() const noexcept { return valid_; }

    [[nodiscard]] bool sign(
        const std::uint8_t* message, const std::size_t message_length,
        std::uint8_t* tag, const std::size_t tag_length) const noexcept
    {
        if (!valid_ || message == nullptr || tag == nullptr ||
            tag_length != kPacketTagSize) return false;
        std::array<std::uint8_t, kSha256Size> full_tag{};
        const bool ok = MbedTlsCrypto::hmac_sha256(
            key_.data(), key_.size(), message, message_length, full_tag.data());
        if (ok) std::copy_n(full_tag.begin(), tag_length, tag);
        detail::secure_zero(full_tag.data(), full_tag.size());
        return ok;
    }

    [[nodiscard]] bool verify(
        const std::uint8_t* message, const std::size_t message_length,
        const std::uint8_t* tag, const std::size_t tag_length) const noexcept
    {
        if (!valid_ || message == nullptr || tag == nullptr ||
            tag_length != kPacketTagSize) return false;
        std::array<std::uint8_t, kPacketTagSize> expected{};
        if (!sign(message, message_length, expected.data(), expected.size())) {
            return false;
        }
        const bool equal = detail::constant_time_equal(
            expected.data(), tag, expected.size());
        detail::secure_zero(expected.data(), expected.size());
        return equal;
    }

private:
    std::array<std::uint8_t, kSha256Size> key_{};
    bool valid_{false};
};

inline bool SessionHandshake::establish(
    const std::array<std::uint8_t, kSha256Size>& pairing_key,
    const AuthChallenge& challenge, const AuthResponse& response,
    HmacAuthenticator& authenticator,
    std::array<std::uint8_t, kSha256Size>& server_proof) noexcept
{
    std::array<std::uint8_t, kSha256Size> session_key{};
    if (!verify_client(pairing_key, challenge, response,
                       session_key, server_proof)) return false;
    authenticator.set_key(session_key);
    detail::secure_zero(session_key.data(), session_key.size());
    return true;
}
struct Packet final {
    PacketType type{PacketType::Heartbeat};
    std::uint32_t client_id{0U};
    std::uint32_t session_id{0U};
    std::uint32_t sequence{0U};
    std::array<std::uint8_t, kMaxPayloadSize> payload{};
    std::size_t payload_length{0U};
};

/** @brief Canonical authenticated wire packet codec with wrap-safe replay gate. */
class ProtocolCodec final {
public:
    ProtocolCodec(
        const std::uint32_t client_id, const std::uint32_t session_id,
        HmacAuthenticator& authenticator) noexcept
        : client_id_(client_id), session_id_(session_id),
          authenticator_(authenticator)
    {
    }

    [[nodiscard]] bool encode(
        const std::uint32_t sequence, const PacketType type,
        const std::uint8_t* payload, const std::size_t payload_length,
        std::uint8_t* output, const std::size_t output_capacity,
        std::size_t& output_length) const noexcept
    {
        output_length = 0U;
        if (client_id_ == 0U || session_id_ == 0U || !authenticator_.valid() ||
            output == nullptr || payload_length > kMaxPayloadSize ||
            (payload_length > 0U && payload == nullptr) ||
            !valid_type(type)) return false;
        const std::size_t data_length = kPacketHeaderSize + payload_length;
        const std::size_t authenticated_length = data_length + kPacketCrcSize;
        const std::size_t total_length = authenticated_length + kPacketTagSize;
        if (output_capacity < total_length) return false;

        output[0] = 0x53U; // "SH"
        output[1] = 0x48U;
        output[2] = 1U;
        output[3] = static_cast<std::uint8_t>(type);
        detail::put_u32(output + 4U, client_id_);
        detail::put_u32(output + 8U, session_id_);
        detail::put_u32(output + 12U, sequence);
        detail::put_u16(output + 16U, static_cast<std::uint16_t>(payload_length));
        if (payload_length > 0U) {
            std::memcpy(output + kPacketHeaderSize, payload, payload_length);
        }
        const std::uint16_t crc = detail::crc16_ccitt_false(output, data_length);
        detail::put_u16(output + data_length, crc);
        // HMAC covers the header, payload and CRC. CRC is only a fast
        // transmission-error check; the keyed tag remains the security control.
        if (!authenticator_.sign(
                output, authenticated_length, output + authenticated_length,
                kPacketTagSize)) return false;
        output_length = total_length;
        return true;
    }

    [[nodiscard]] Status decode(
        const std::uint8_t* input, const std::size_t input_length,
        Packet& packet) noexcept
    {
        packet = {};
        if (input == nullptr ||
            input_length < kPacketHeaderSize + kPacketCrcSize + kPacketTagSize ||
            input[0] != 0x53U || input[1] != 0x48U || input[2] != 1U ||
            !detail::valid_packet_type(input[3])) return Status::Invalid;

        const std::uint32_t client = detail::get_u32(input + 4U);
        const std::uint32_t session = detail::get_u32(input + 8U);
        const std::uint32_t sequence = detail::get_u32(input + 12U);
        const std::size_t payload_length = detail::get_u16(input + 16U);
        const std::size_t data_length = kPacketHeaderSize + payload_length;
        const std::size_t authenticated_length = data_length + kPacketCrcSize;
        if (payload_length > kMaxPayloadSize ||
            input_length != authenticated_length + kPacketTagSize) {
            return Status::Invalid;
        }
        const std::uint16_t received_crc = detail::get_u16(input + data_length);
        const std::uint16_t calculated_crc =
            detail::crc16_ccitt_false(input, data_length);
        if (received_crc != calculated_crc) return Status::CrcMismatch;
        if (client != client_id_ || session != session_id_ ||
            client_id_ == 0U || session_id_ == 0U) return Status::NotOwner;
        if (last_sequence_seen_ &&
            !sequence_is_newer(sequence, last_sequence_)) return Status::Replay;
        if (!authenticator_.verify(
                input, authenticated_length, input + authenticated_length,
                kPacketTagSize)) return Status::Unauthenticated;

        packet.type = static_cast<PacketType>(input[3]);
        packet.client_id = client;
        packet.session_id = session;
        packet.sequence = sequence;
        packet.payload_length = payload_length;
        if (payload_length > 0U) {
            std::memcpy(packet.payload.data(), input + kPacketHeaderSize, payload_length);
        }
        last_sequence_ = sequence;
        last_sequence_seen_ = true;
        return Status::Ok;
    }

    void invalidate_session() noexcept
    {
        authenticator_.clear();
        client_id_ = 0U;
        session_id_ = 0U;
        reset_replay();
    }

    void reset_replay() noexcept
    {
        last_sequence_ = 0U;
        last_sequence_seen_ = false;
    }

    [[nodiscard]] std::uint32_t client_id() const noexcept { return client_id_; }
    [[nodiscard]] std::uint32_t session_id() const noexcept { return session_id_; }

    [[nodiscard]] static bool sequence_is_newer(
        const std::uint32_t candidate, const std::uint32_t previous) noexcept
    {
        const std::uint32_t delta = candidate - previous;
        return delta != 0U && delta < 0x80000000U;
    }

private:
    [[nodiscard]] static bool valid_type(const PacketType type) noexcept
    {
        return detail::valid_packet_type(static_cast<std::uint8_t>(type));
    }

    std::uint32_t client_id_{0U};
    std::uint32_t session_id_{0U};
    HmacAuthenticator& authenticator_;
    std::uint32_t last_sequence_{0U};
    bool last_sequence_seen_{false};
};

class HeartbeatMonitor final {
public:
    explicit HeartbeatMonitor(const std::uint64_t timeout_us = 3000000U) noexcept
        : timeout_(timeout_us)
    {
    }

    void authenticated_heartbeat(
        const std::uint64_t now_us, const std::uint32_t client_id) noexcept
    {
        last_ = now_us;
        client_id_ = client_id;
        seen_ = client_id != 0U;
    }

    void reset() noexcept
    {
        last_ = 0U;
        client_id_ = 0U;
        seen_ = false;
    }

    [[nodiscard]] bool fresh(const std::uint64_t now_us) const noexcept
    {
        return seen_ && now_us >= last_ && now_us - last_ <= timeout_;
    }
    [[nodiscard]] bool seen() const noexcept { return seen_; }

    [[nodiscard]] msg::LinkStatus status(
        const std::uint64_t now_us, const std::int8_t rssi_dbm,
        const RssiThresholds thresholds = {}) const noexcept
    {
        msg::LinkStatus result{};
        result.timestamp = now_us;
        result.timestamp_sample = seen_ ? last_ : 0U;
        result.rssi_dbm = rssi_dbm;
        const RssiThresholds safe_thresholds = thresholds.valid()
            ? thresholds : RssiThresholds{};
        const RssiClass classification = classify_rssi(rssi_dbm, safe_thresholds);
        result.signal_quality = classification == RssiClass::Good
            ? msg::SignalQuality::Good
            : (classification == RssiClass::Weak
                ? msg::SignalQuality::Weak : msg::SignalQuality::Critical);
        result.active_client_id = fresh(now_us) ? client_id_ : 0U;
        result.heartbeat_valid = fresh(now_us);
        result.connected = result.heartbeat_valid;
        const std::uint64_t age_ms = !seen_
            ? std::numeric_limits<std::uint32_t>::max()
            : (now_us >= last_ ? (now_us - last_) / 1000U : 0U);
        result.comms_lost_ms = static_cast<std::uint32_t>(
            std::min<std::uint64_t>(age_ms, std::numeric_limits<std::uint32_t>::max()));
        result.valid = true;
        return result;
    }

private:
    std::uint64_t timeout_{3000000U};
    std::uint64_t last_{0U};
    std::uint32_t client_id_{0U};
    bool seen_{false};
};

struct ManualControlPayload final {
    float roll{0.0F};
    float pitch{0.0F};
    float yaw{0.0F};
    float throttle{0.5F};
};

class ManualControlCodec final {
public:
    static constexpr std::size_t kPayloadSize = 8U;

    [[nodiscard]] static bool encode(
        const ManualControlPayload& manual,
        std::uint8_t output[kPayloadSize]) noexcept
    {
        if (output == nullptr || !std::isfinite(manual.roll) ||
            !std::isfinite(manual.pitch) || !std::isfinite(manual.yaw) ||
            !std::isfinite(manual.throttle) ||
            manual.roll < -1.0F || manual.roll > 1.0F ||
            manual.pitch < -1.0F || manual.pitch > 1.0F ||
            manual.yaw < -1.0F || manual.yaw > 1.0F ||
            manual.throttle < 0.0F || manual.throttle > 1.0F) return false;
        const auto roll = static_cast<std::int16_t>(std::clamp(std::lround(manual.roll * 32768.0F), -32768L, 32767L));
        const auto pitch = static_cast<std::int16_t>(std::clamp(std::lround(manual.pitch * 32768.0F), -32768L, 32767L));
        const auto yaw = static_cast<std::int16_t>(std::clamp(std::lround(manual.yaw * 32768.0F), -32768L, 32767L));
        const auto throttle = static_cast<std::uint16_t>(
            std::lround(manual.throttle * 65535.0F));
        detail::put_u16(output, static_cast<std::uint16_t>(roll));
        detail::put_u16(output + 2U, static_cast<std::uint16_t>(pitch));
        detail::put_u16(output + 4U, static_cast<std::uint16_t>(yaw));
        detail::put_u16(output + 6U, throttle);
        return true;
    }

    [[nodiscard]] static bool decode(
        const std::uint8_t* input, const std::size_t length,
        const std::uint64_t received_at_us, const std::uint32_t sequence,
        msg::ManualControlSetpoint& output) noexcept
    {
        output = {};
        if (input == nullptr || length != kPayloadSize) return false;
        const auto decode_q15 = [](const std::uint16_t raw) noexcept {
            const std::int32_t signed_value = raw >= 0x8000U
                ? static_cast<std::int32_t>(raw) - 65536
                : static_cast<std::int32_t>(raw);
            return static_cast<float>(signed_value) / 32768.0F;
        };
        const auto roll = decode_q15(detail::get_u16(input));
        const auto pitch = decode_q15(detail::get_u16(input + 2U));
        const auto yaw = decode_q15(detail::get_u16(input + 4U));
        const auto throttle = detail::get_u16(input + 6U);
        output.timestamp = received_at_us;
        output.timestamp_sample = received_at_us; // FC receive clock, never phone wall-clock.
        output.roll = roll;
        output.pitch = pitch;
        output.yaw = yaw;
        output.throttle = static_cast<float>(throttle) / 65535.0F;
        output.seq = sequence;
        output.valid = std::isfinite(output.roll) && std::isfinite(output.pitch) &&
                       std::isfinite(output.yaw) && std::isfinite(output.throttle);
        return output.valid;
    }
};

class VehicleCommandCodec final {
public:
    static_assert(sizeof(float) == sizeof(std::uint32_t),
                  "Wire protocol requires IEEE-754 binary32 floats");
    static constexpr std::size_t kPayloadSize = 29U;

    [[nodiscard]] static bool encode(
        const msg::VehicleCommand& command,
        std::uint8_t output[kPayloadSize]) noexcept
    {
        if (output == nullptr || !command.valid) return false;
        const auto raw = static_cast<std::uint16_t>(command.command);
        if (raw < 1U || raw > 5U) return false;
        output[0] = static_cast<std::uint8_t>(raw);
        for (std::size_t i = 0U; i < 7U; ++i) {
            if (!std::isfinite(command.param[i])) return false;
            std::uint32_t bits = 0U;
            std::memcpy(&bits, &command.param[i], sizeof(bits));
            detail::put_u32(output + 1U + i * 4U, bits);
        }
        return true;
    }

    [[nodiscard]] static bool decode(
        const std::uint8_t* input, const std::size_t length,
        const std::uint64_t received_at_us, const std::uint32_t client_id,
        const std::uint32_t sequence, msg::VehicleCommand& output) noexcept
    {
        output = {};
        if (input == nullptr || length != kPayloadSize ||
            input[0] < 1U || input[0] > 5U || client_id == 0U) return false;
        output.command = static_cast<msg::VehicleCommandId>(input[0]);
        for (std::size_t i = 0U; i < 7U; ++i) {
            const std::uint32_t bits = detail::get_u32(input + 1U + i * 4U);
            std::memcpy(&output.param[i], &bits, sizeof(bits));
            if (!std::isfinite(output.param[i])) return false;
        }
        output.timestamp = received_at_us;
        output.timestamp_sample = received_at_us;
        output.source_client_id = client_id;
        output.sequence = sequence;
        output.valid = true;
        return true;
    }
};

struct TelemetrySnapshot final {
    std::uint64_t timestamp_us{0U};
    float altitude_m{0.0F};
    std::uint32_t flight_time_s{0U};
    std::int8_t rssi_dbm{-127};
    msg::SignalQuality signal_quality{msg::SignalQuality::Unknown};
    std::array<float, 3U> accel_m_s2{};
    std::array<float, 3U> gyro_rad_s{};
    float baro_altitude_m{0.0F};
    float distance_m{0.0F};
    float temperature_c{0.0F};
    float humidity_percent{0.0F};
    bool altitude_valid{false};
    bool flight_time_valid{false};
    bool link_valid{false};
    bool accel_valid{false};
    bool gyro_valid{false};
    bool barometer_valid{false};
    bool distance_valid{false};
    bool sht30_valid{false};
};

/** @brief Age limits for telemetry fields; all timestamps are FC monotonic microseconds. */
struct TelemetryFreshness final {
    std::uint64_t altitude_max_age_us{250000U};
    std::uint64_t imu_max_age_us{100000U};
    std::uint64_t distance_max_age_us{250000U};
    std::uint64_t hygrometer_max_age_us{2000000U};
    std::uint64_t link_max_age_us{3000000U};
};

/**
 * @brief Build telemetry only from currently valid, fresh message samples.
 *
 * Invalid/stale sensor values remain zero with their validity bit clear;
 * previous values are never retained by this stateless builder.
 */
class TelemetrySnapshotBuilder final {
public:
    [[nodiscard]] static TelemetrySnapshot build(
        const std::uint64_t now_us,
        const std::uint32_t flight_time_s,
        const bool flight_time_valid,
        const msg::VehicleAirData& air_data,
        const msg::SensorCombined& combined,
        const msg::DistanceSensor& distance,
        const msg::SensorHygrometer& hygrometer,
        const msg::LinkStatus& link,
        const TelemetryFreshness freshness = {}) noexcept
    {
        TelemetrySnapshot output{};
        output.timestamp_us = now_us;
        output.flight_time_s = flight_time_s;
        output.flight_time_valid = flight_time_valid;

        if (freshness.altitude_max_age_us > 0U &&
            is_fresh(now_us, air_data.timestamp_sample, freshness.altitude_max_age_us) &&
            air_data.valid && std::isfinite(air_data.baro_alt_rel_m)) {
            output.altitude_m = air_data.baro_alt_rel_m;
            output.altitude_valid = true;
            output.baro_altitude_m = air_data.baro_alt_rel_m;
            output.barometer_valid = true;
        }

        const bool imu_fresh = freshness.imu_max_age_us > 0U &&
            combined.valid &&
            is_fresh(now_us, combined.timestamp_sample, freshness.imu_max_age_us);
        if (imu_fresh && (combined.valid_flags & 0x02U) != 0U &&
            finite3(combined.accel_m_s2)) {
            std::copy_n(combined.accel_m_s2, 3U, output.accel_m_s2.begin());
            output.accel_valid = true;
        }
        if (imu_fresh && (combined.valid_flags & 0x01U) != 0U &&
            finite3(combined.gyro_rad)) {
            std::copy_n(combined.gyro_rad, 3U, output.gyro_rad_s.begin());
            output.gyro_valid = true;
        }

        if (freshness.distance_max_age_us > 0U && distance.valid &&
            distance.range_status == 0U && distance.signal_quality > 0U &&
            is_fresh(now_us, distance.timestamp_sample, freshness.distance_max_age_us) &&
            std::isfinite(distance.current_distance_m) &&
            std::isfinite(distance.min_distance_m) &&
            std::isfinite(distance.max_distance_m) &&
            distance.min_distance_m >= 0.0F &&
            distance.max_distance_m >= distance.min_distance_m &&
            distance.current_distance_m >= distance.min_distance_m &&
            distance.current_distance_m <= distance.max_distance_m) {
            output.distance_m = distance.current_distance_m;
            output.distance_valid = true;
        }

        if (freshness.hygrometer_max_age_us > 0U && hygrometer.valid &&
            is_fresh(now_us, hygrometer.timestamp_sample, freshness.hygrometer_max_age_us) &&
            std::isfinite(hygrometer.temperature_c) &&
            std::isfinite(hygrometer.humidity_rh) &&
            hygrometer.humidity_rh >= 0.0F && hygrometer.humidity_rh <= 100.0F) {
            output.temperature_c = hygrometer.temperature_c;
            output.humidity_percent = hygrometer.humidity_rh;
            output.sht30_valid = true;
        }

        if (freshness.link_max_age_us > 0U && link.valid &&
            link.connected && link.heartbeat_valid &&
            is_fresh(now_us, link.timestamp_sample, freshness.link_max_age_us) &&
            static_cast<std::uint8_t>(link.signal_quality) >
                static_cast<std::uint8_t>(msg::SignalQuality::Unknown) &&
            static_cast<std::uint8_t>(link.signal_quality) <=
                static_cast<std::uint8_t>(msg::SignalQuality::Critical)) {
            output.rssi_dbm = link.rssi_dbm;
            output.signal_quality = link.signal_quality;
            output.link_valid = true;
        }
        return output;
    }

private:
    [[nodiscard]] static bool is_fresh(
        const std::uint64_t now_us, const std::uint64_t sample_us,
        const std::uint64_t maximum_age_us) noexcept
    {
        return sample_us != 0U && now_us >= sample_us &&
               now_us - sample_us <= maximum_age_us;
    }

    [[nodiscard]] static bool finite3(const float values[3U]) noexcept
    {
        return std::isfinite(values[0U]) && std::isfinite(values[1U]) &&
               std::isfinite(values[2U]);
    }
};

/** @brief Explicit-validity, fixed-size big-endian telemetry wire format. */
class TelemetryCodec final {
public:
    static constexpr std::size_t kWireSize = 45U;
    static constexpr std::uint8_t kVersion = 1U;

    [[nodiscard]] static bool encode(
        const TelemetrySnapshot& input,
        std::uint8_t* output, const std::size_t capacity) noexcept
    {
        if (output == nullptr || capacity < kWireSize) return false;
        std::int64_t altitude_mm = 0;
        std::int64_t baro_altitude_mm = 0;
        std::int64_t distance_mm = 0;
        std::int64_t temperature_centi = 0;
        std::int64_t humidity_centi = 0;
        std::array<std::int64_t, 3U> accel_milli{};
        std::array<std::int64_t, 3U> gyro_milli{};
        if ((input.altitude_valid &&
             !scale_signed(input.altitude_m, 1000.0, std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max(), altitude_mm)) ||
            (input.barometer_valid &&
             !scale_signed(input.baro_altitude_m, 1000.0, std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max(),
                           baro_altitude_mm)) ||
            (input.distance_valid &&
             !scale_unsigned(input.distance_m, 1000.0, std::numeric_limits<std::uint16_t>::max(), distance_mm)) ||
            (input.sht30_valid &&
             (!scale_signed(input.temperature_c, 100.0, std::numeric_limits<std::int16_t>::min(), std::numeric_limits<std::int16_t>::max(),
                            temperature_centi) ||
              !scale_unsigned(input.humidity_percent, 100.0, std::numeric_limits<std::uint16_t>::max(),
                              humidity_centi)))) return false;
        for (std::size_t i = 0U; i < 3U; ++i) {
            if (input.accel_valid &&
                !scale_signed(input.accel_m_s2[i], 1000.0, std::numeric_limits<std::int16_t>::min(), std::numeric_limits<std::int16_t>::max(),
                              accel_milli[i])) return false;
            if (input.gyro_valid &&
                !scale_signed(input.gyro_rad_s[i], 1000.0, std::numeric_limits<std::int16_t>::min(), std::numeric_limits<std::int16_t>::max(),
                              gyro_milli[i])) return false;
        }
        if (input.link_valid &&
            static_cast<std::uint8_t>(input.signal_quality) >
                static_cast<std::uint8_t>(msg::SignalQuality::Critical)) return false;

        std::uint16_t flags = 0U;
        if (input.altitude_valid) flags |= 1U << 0U;
        if (input.flight_time_valid) flags |= 1U << 1U;
        if (input.link_valid) flags |= 1U << 2U;
        if (input.accel_valid) flags |= 1U << 3U;
        if (input.gyro_valid) flags |= 1U << 4U;
        if (input.barometer_valid) flags |= 1U << 5U;
        if (input.distance_valid) flags |= 1U << 6U;
        if (input.sht30_valid) flags |= 1U << 7U;

        output[0] = 'T'; output[1] = 'L'; output[2] = kVersion;
        detail::put_u16(output + 3U, flags);
        detail::put_u64(output + 5U, input.timestamp_us);
        detail::put_u32(output + 13U, input.altitude_valid
            ? static_cast<std::uint32_t>(static_cast<std::int32_t>(altitude_mm)) : 0U);
        detail::put_u32(output + 17U, input.flight_time_valid
            ? input.flight_time_s : 0U);
        output[21] = static_cast<std::uint8_t>(input.link_valid ? input.rssi_dbm : -127);
        output[22] = input.link_valid
            ? static_cast<std::uint8_t>(input.signal_quality)
            : static_cast<std::uint8_t>(msg::SignalQuality::Unknown);

        for (std::size_t i = 0U; i < 3U; ++i) {
            const auto accel = input.accel_valid
                ? static_cast<std::int16_t>(accel_milli[i]) : 0;
            const auto gyro = input.gyro_valid
                ? static_cast<std::int16_t>(gyro_milli[i]) : 0;
            detail::put_u16(output + 23U + i * 2U, static_cast<std::uint16_t>(accel));
            detail::put_u16(output + 29U + i * 2U, static_cast<std::uint16_t>(gyro));
        }
        detail::put_u32(output + 35U, input.barometer_valid
            ? static_cast<std::uint32_t>(static_cast<std::int32_t>(baro_altitude_mm)) : 0U);
        detail::put_u16(output + 39U, input.distance_valid
            ? static_cast<std::uint16_t>(distance_mm) : 0U);
        const auto temperature = input.sht30_valid
            ? static_cast<std::int16_t>(temperature_centi) : 0;
        const auto humidity = input.sht30_valid
            ? static_cast<std::uint16_t>(humidity_centi) : 0U;
        detail::put_u16(output + 41U, static_cast<std::uint16_t>(temperature));
        detail::put_u16(output + 43U, humidity);
        return true;
    }

    [[nodiscard]] static std::uint16_t validity_flags(
        const std::uint8_t* input, const std::size_t length) noexcept
    {
        if (input == nullptr || length != kWireSize ||
            input[0] != 'T' || input[1] != 'L' || input[2] != kVersion) return 0U;
        return detail::get_u16(input + 3U);
    }

private:
    [[nodiscard]] static bool scale_signed(
        const float value, const double scale,
        const std::int64_t minimum, const std::int64_t maximum,
        std::int64_t& output) noexcept
    {
        if (!std::isfinite(value)) return false;
        const double scaled = static_cast<double>(value) * scale;
        if (scaled < static_cast<double>(minimum) - 0.5 ||
            scaled > static_cast<double>(maximum) + 0.5) return false;
        const long long rounded = std::llround(scaled);
        if (rounded < minimum || rounded > maximum) return false;
        output = static_cast<std::int64_t>(rounded);
        return true;
    }

    [[nodiscard]] static bool scale_unsigned(
        const float value, const double scale,
        const std::int64_t maximum, std::int64_t& output) noexcept
    {
        if (!std::isfinite(value) || value < 0.0F) return false;
        const double scaled = static_cast<double>(value) * scale;
        if (scaled > static_cast<double>(maximum) + 0.5) return false;
        const long long rounded = std::llround(scaled);
        if (rounded < 0 || rounded > maximum) return false;
        output = static_cast<std::int64_t>(rounded);
        return true;
    }
};

class Publisher {
public:
    virtual ~Publisher() = default;
    virtual void publish_manual(const msg::ManualControlSetpoint& value) noexcept = 0;
    virtual void publish_command(const msg::VehicleCommand& value) noexcept = 0;
    virtual void publish_link(const msg::LinkStatus& value) noexcept = 0;
};

/** @brief Host-testable protocol endpoint over the platform's opaque transport. */
/** @brief Server-side handshake state machine over fixed wire frames. */
class WifiLinkHandshakeServer final {
public:
    WifiLinkHandshakeServer(
        platform::RandomSource& random,
        const std::array<std::uint8_t, 6U>& device_id,
        const std::array<std::uint8_t, kSha256Size>& pairing_key,
        HmacAuthenticator& authenticator) noexcept
        : random_(random), device_id_(device_id), pairing_key_(pairing_key),
          authenticator_(authenticator)
    {
    }

    ~WifiLinkHandshakeServer()
    {
        abort();
        detail::secure_zero(pairing_key_.data(), pairing_key_.size());
    }

    WifiLinkHandshakeServer(const WifiLinkHandshakeServer&) = delete;
    WifiLinkHandshakeServer& operator=(const WifiLinkHandshakeServer&) = delete;

    [[nodiscard]] bool begin(
        std::uint8_t* output, const std::size_t capacity) noexcept
    {
        if (output == nullptr || capacity < HandshakeCodec::kChallengeSize) return false;
        authenticator_.clear();
        client_id_ = 0U;
        session_id_ = 0U;
        abort();
        challenge_valid_ = SessionHandshake::create_challenge(
            random_, device_id_, challenge_);
        return challenge_valid_ && HandshakeCodec::encode_challenge(
            challenge_, output, capacity);
    }

    [[nodiscard]] bool complete(
        const std::uint8_t* response_frame, const std::size_t response_length,
        std::uint8_t* output, const std::size_t capacity) noexcept
    {
        if (!challenge_valid_ || output == nullptr ||
            capacity < HandshakeCodec::kServerProofSize) return false;
        AuthResponse response{};
        if (!HandshakeCodec::decode_response(
                response_frame, response_length, response)) return false;
        std::array<std::uint8_t, kSha256Size> proof{};
        if (!SessionHandshake::establish(
                pairing_key_, challenge_, response, authenticator_, proof)) return false;
        const bool encoded = HandshakeCodec::encode_server_proof(
            challenge_.session_id, proof, output, capacity);
        detail::secure_zero(proof.data(), proof.size());
        if (!encoded) {
            authenticator_.clear();
            client_id_ = 0U;
            session_id_ = 0U;
            return false;
        }
        client_id_ = response.client_id;
        session_id_ = challenge_.session_id;
        challenge_valid_ = false;
        return true;
    }

    void abort() noexcept
    {
        challenge_valid_ = false;
        detail::secure_zero(&challenge_, sizeof(challenge_));
    }

    [[nodiscard]] std::uint32_t client_id() const noexcept { return client_id_; }
    [[nodiscard]] std::uint32_t session_id() const noexcept { return session_id_; }

private:
    platform::RandomSource& random_;
    std::array<std::uint8_t, 6U> device_id_{};
    std::array<std::uint8_t, kSha256Size> pairing_key_{};
    HmacAuthenticator& authenticator_;
    AuthChallenge challenge_{};
    std::uint32_t client_id_{0U};
    std::uint32_t session_id_{0U};
    bool challenge_valid_{false};
};

class WifiLinkEndpoint final {
public:
    WifiLinkEndpoint(
        platform::WifiTransport& transport,
        SessionManager& sessions,
        ProtocolCodec& codec,
        HeartbeatMonitor& heartbeat,
        Publisher& publisher) noexcept
        : transport_(transport), sessions_(sessions), codec_(codec),
          heartbeat_(heartbeat), publisher_(publisher)
    {
    }

    [[nodiscard]] Status poll(
        const std::uint64_t now_us,
        const std::uint32_t timeout_us = 0U) noexcept
    {
        if (!transport_.connected()) {
            invalidate_peer(now_us, -127);
            return Status::Disconnected;
        }

        std::array<std::uint8_t, kMaxPacketSize> wire{};
        std::size_t received = 0U;
        const platform::WifiStatus transport_status = transport_.receive(
            wire.data(), wire.size(), received, timeout_us);
        if (transport_status == platform::WifiStatus::Timeout) {
            std::int8_t current_rssi = -127;
            (void)transport_.client_rssi(current_rssi);
            if (heartbeat_.seen() && !heartbeat_.fresh(now_us)) {
                invalidate_peer(now_us, current_rssi);
            } else if (may_publish_link_status()) {
                publisher_.publish_link(heartbeat_.status(now_us, current_rssi));
            }
            return Status::Timeout;
        }
        if (transport_status == platform::WifiStatus::Disconnected) {
            invalidate_peer(now_us, -127);
            return Status::Disconnected;
        }
        if (transport_status == platform::WifiStatus::BufferTooSmall) {
            return Status::BufferTooSmall;
        }
        if (transport_status != platform::WifiStatus::Ok) return Status::IoError;
        if (received > wire.size()) return Status::Invalid;

        Packet packet{};
        const Status decoded = codec_.decode(wire.data(), received, packet);
        if (decoded != Status::Ok) return decoded;

        std::int8_t rssi = -127;
        (void)transport_.client_rssi(rssi);
        switch (packet.type) {
        case PacketType::StartControl:
            if (packet.payload_length != 0U) return Status::Invalid;
            // A successful application handshake is not a heartbeat. The peer
            // must first prove liveness with an authenticated heartbeat.
            if (!heartbeat_.fresh(now_us)) return Status::Unauthenticated;
            if (!sessions_.claim_control(packet.client_id, packet.session_id)) {
                return Status::NotOwner;
            }
            publisher_.publish_link(heartbeat_.status(now_us, rssi));
            return Status::Ok;

        case PacketType::StopControl:
            if (packet.payload_length != 0U) return Status::Invalid;
            if (!sessions_.is_control_owner(packet.client_id, packet.session_id)) {
                return Status::NotOwner;
            }
            sessions_.release_control(packet.client_id, packet.session_id);
            // Releasing control does not mean the Wi-Fi/authenticated heartbeat
            // connection has disconnected. Keep the heartbeat monitor alive.
            publisher_.publish_link(heartbeat_.status(now_us, rssi));
            return Status::Ok;

        case PacketType::Heartbeat:
            if (packet.payload_length != 0U) return Status::Invalid;
            heartbeat_.authenticated_heartbeat(now_us, packet.client_id);
            // A non-owner's heartbeat must not overwrite the current owner's
            // global LinkStatus or refresh the owner's loss timer.
            if (may_publish_link_status()) {
                publisher_.publish_link(heartbeat_.status(now_us, rssi));
            }
            return Status::Ok;

        case PacketType::ManualControl: {
            if (!sessions_.is_control_owner(packet.client_id, packet.session_id)) {
                return Status::NotOwner;
            }
            if (!heartbeat_.fresh(now_us)) {
                invalidate_peer(now_us, rssi);
                return Status::Unauthenticated;
            }
            msg::ManualControlSetpoint manual{};
            if (!ManualControlCodec::decode(
                    packet.payload.data(), packet.payload_length, now_us,
                    packet.sequence, manual)) return Status::Invalid;
            publisher_.publish_manual(manual);
            return Status::Ok;
        }

        case PacketType::VehicleCommand: {
            if (!sessions_.is_control_owner(packet.client_id, packet.session_id)) {
                return Status::NotOwner;
            }
            if (!heartbeat_.fresh(now_us)) {
                invalidate_peer(now_us, rssi);
                return Status::Unauthenticated;
            }
            msg::VehicleCommand command{};
            if (!VehicleCommandCodec::decode(
                    packet.payload.data(), packet.payload_length, now_us,
                    packet.client_id, packet.sequence, command)) return Status::Invalid;
            publisher_.publish_command(command);
            return Status::Ok;
        }

        case PacketType::Telemetry:
            return Status::Invalid;
        }
        return Status::Invalid;
    }

    [[nodiscard]] Status send_telemetry(
        const std::uint32_t sequence, const TelemetrySnapshot& telemetry) noexcept
    {
        if (!sessions_.is_control_owner(codec_.client_id(), codec_.session_id())) {
            return Status::NotOwner;
        }
        if (!heartbeat_.fresh(telemetry.timestamp_us)) {
            invalidate_peer(telemetry.timestamp_us, -127);
            return Status::Unauthenticated;
        }
        std::array<std::uint8_t, TelemetryCodec::kWireSize> payload{};
        if (!TelemetryCodec::encode(telemetry, payload.data(), payload.size())) {
            return Status::Invalid;
        }
        std::array<std::uint8_t, kMaxPacketSize> wire{};
        std::size_t wire_length = 0U;
        if (!codec_.encode(
                sequence, PacketType::Telemetry, payload.data(), payload.size(),
                wire.data(), wire.size(), wire_length)) return Status::Unauthenticated;
        return transport_.send(wire.data(), wire_length) == platform::WifiStatus::Ok
            ? Status::Ok : Status::IoError;
    }

private:
    [[nodiscard]] bool is_owner() const noexcept
    {
        return sessions_.is_control_owner(codec_.client_id(), codec_.session_id());
    }

    [[nodiscard]] bool may_publish_link_status() const noexcept
    {
        return sessions_.owner() == 0U || is_owner();
    }

    void invalidate_peer(
        const std::uint64_t now_us, const std::int8_t rssi_dbm) noexcept
    {
        const bool was_owner = is_owner();
        if (was_owner) {
            sessions_.release_control(codec_.client_id(), codec_.session_id());
        }
        codec_.invalidate_session();
        heartbeat_.reset();
        if (was_owner || sessions_.owner() == 0U) {
            publisher_.publish_link(heartbeat_.status(now_us, rssi_dbm));
        }
    }

    platform::WifiTransport& transport_;
    SessionManager& sessions_;
    ProtocolCodec& codec_;
    HeartbeatMonitor& heartbeat_;
    Publisher& publisher_;
};

} // namespace shahbaz::modules::wifi_link
