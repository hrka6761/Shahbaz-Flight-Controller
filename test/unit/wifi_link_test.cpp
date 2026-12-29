#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

#include <gtest/gtest.h>

#include "shahbaz/modules/wifi_link/WifiLink.hpp"

namespace {
using namespace shahbaz::modules::wifi_link;
using shahbaz::msg::ManualControlSetpoint;
using shahbaz::msg::VehicleCommand;
using shahbaz::msg::VehicleCommandId;
using shahbaz::platform::WifiStatus;
using shahbaz::platform::WifiTransport;

class DeterministicRandom final : public shahbaz::platform::RandomSource {
public:
    explicit DeterministicRandom(const std::uint8_t seed = 1U) noexcept : next_(seed) {}
    bool fill(std::uint8_t* output, const std::size_t length) noexcept override
    {
        if (output == nullptr) return false;
        for (std::size_t i = 0U; i < length; ++i) output[i] = next_++;
        return true;
    }
private:
    std::uint8_t next_{1U};
};

class MockWifiTransport final : public WifiTransport {
public:
    WifiStatus receive(
        std::uint8_t* output, const std::size_t capacity,
        std::size_t& received_length, std::uint32_t) noexcept override
    {
        received_length = 0U;
        if (!connected_) return WifiStatus::Disconnected;
        if (!has_packet_) return WifiStatus::Timeout;
        if (packet_length_ > capacity) return WifiStatus::BufferTooSmall;
        std::memcpy(output, packet_.data(), packet_length_);
        received_length = packet_length_;
        has_packet_ = false;
        return WifiStatus::Ok;
    }

    WifiStatus send(const std::uint8_t* data, const std::size_t length) noexcept override
    {
        if (!connected_) return WifiStatus::Disconnected;
        if (data == nullptr || length > sent_.size()) return WifiStatus::BufferTooSmall;
        std::memcpy(sent_.data(), data, length);
        sent_length_ = length;
        return WifiStatus::Ok;
    }

    bool connected() const noexcept override { return connected_; }

    WifiStatus client_rssi(std::int8_t& rssi_dbm) const noexcept override
    {
        if (!connected_) return WifiStatus::Disconnected;
        rssi_dbm = rssi_dbm_;
        return WifiStatus::Ok;
    }

    void set_rssi(const std::int8_t value) noexcept { rssi_dbm_ = value; }

    void queue(const std::uint8_t* data, const std::size_t length) noexcept
    {
        if (data == nullptr || length > packet_.size()) return;
        std::memcpy(packet_.data(), data, length);
        packet_length_ = length;
        has_packet_ = true;
    }

    void disconnect() noexcept { connected_ = false; }
    [[nodiscard]] const std::uint8_t* sent_data() const noexcept { return sent_.data(); }
    [[nodiscard]] std::size_t sent_length() const noexcept { return sent_length_; }

private:
    std::array<std::uint8_t, kMaxPacketSize> packet_{};
    std::array<std::uint8_t, kMaxPacketSize> sent_{};
    std::size_t packet_length_{0U};
    std::size_t sent_length_{0U};
    bool has_packet_{false};
    bool connected_{true};
    std::int8_t rssi_dbm_{-55};
};

class MockPublisher final : public Publisher {
public:
    void publish_manual(const ManualControlSetpoint& value) noexcept override
    {
        manual = value;
        ++manual_count;
    }
    void publish_command(const VehicleCommand& value) noexcept override
    {
        command = value;
        ++command_count;
    }
    void publish_link(const shahbaz::msg::LinkStatus& value) noexcept override
    {
        link = value;
        ++link_count;
    }

    ManualControlSetpoint manual{};
    VehicleCommand command{};
    shahbaz::msg::LinkStatus link{};
    std::uint32_t manual_count{0U};
    std::uint32_t command_count{0U};
    std::uint32_t link_count{0U};
};

struct SessionFixture final {
    AuthChallenge challenge{};
    AuthResponse response{};
    std::array<std::uint8_t, kSha256Size> pairing_key{};
    std::array<std::uint8_t, kSha256Size> session_key{};
    std::array<std::uint8_t, kSha256Size> server_proof{};
    bool valid{false};

    explicit SessionFixture(
        const std::uint32_t client_id = 42U,
        const std::uint8_t random_seed = 1U,
        const std::uint8_t client_nonce_seed = 0xA0U)
    {
        constexpr std::array<std::uint8_t, 6U> device{{1U,2U,3U,4U,5U,6U}};
        constexpr std::uint8_t passphrase[] = "flight-controller-wifi";
        if (!PairingKey::derive_from_wifi_passphrase(
                passphrase, sizeof(passphrase) - 1U, device, pairing_key)) return;
        DeterministicRandom random(random_seed);
        if (!SessionHandshake::create_challenge(random, device, challenge)) return;
        response.client_id = client_id;
        for (std::size_t i = 0U; i < response.client_nonce.size(); ++i) {
            response.client_nonce[i] = static_cast<std::uint8_t>(client_nonce_seed + i);
        }
        if (!SessionHandshake::build_client_proof(
                pairing_key, challenge, response.client_id,
                response.client_nonce, response.client_proof)) return;
        if (!SessionHandshake::verify_client(
                pairing_key, challenge, response, session_key, server_proof)) return;
        valid = SessionHandshake::verify_server(
            session_key, challenge, response, server_proof);
    }
};

TEST(WifiLinkCrypto, MatchesHmacPbkdf2AndHkdfSha256KnownVectors)
{
    std::array<std::uint8_t, 20U> hmac_key{};
    hmac_key.fill(0x0BU);
    constexpr std::uint8_t hmac_message[] = "Hi There";
    constexpr std::array<std::uint8_t, 32U> expected_hmac{{
        0xB0,0x34,0x4C,0x61,0xD8,0xDB,0x38,0x53,0x5C,0xA8,0xAF,0xCE,0xAF,0x0B,0xF1,0x2B,
        0x88,0x1D,0xC2,0x00,0xC9,0x83,0x3D,0xA7,0x26,0xE9,0x37,0x6C,0x2E,0x32,0xCF,0xF7
    }};
    std::array<std::uint8_t, 32U> output{};
    ASSERT_TRUE(MbedTlsCrypto::hmac_sha256(
        hmac_key.data(), hmac_key.size(), hmac_message,
        sizeof(hmac_message) - 1U, output.data()));
    EXPECT_EQ(output, expected_hmac);

    constexpr std::uint8_t crc_vector[] = "123456789";
    EXPECT_EQ(detail::crc16_ccitt_false(crc_vector, sizeof(crc_vector) - 1U),
              0x29B1U);

    constexpr std::uint8_t password[] = "password";
    constexpr std::uint8_t salt[] = "salt";
    constexpr std::array<std::uint8_t, 32U> expected_pbkdf2{{
        0x12,0x0F,0xB6,0xCF,0xFC,0xF8,0xB3,0x2C,0x43,0xE7,0x22,0x52,0x56,0xC4,0xF8,0x37,
        0xA8,0x65,0x48,0xC9,0x2C,0xCC,0x35,0x48,0x08,0x05,0x98,0x7C,0xB7,0x0B,0xE1,0x7B
    }};
    ASSERT_TRUE(MbedTlsCrypto::pbkdf2_sha256(
        password, sizeof(password) - 1U, salt, sizeof(salt) - 1U,
        1U, output.data()));
    EXPECT_EQ(output, expected_pbkdf2);

    std::array<std::uint8_t, 22U> ikm{};
    ikm.fill(0x0BU);
    constexpr std::array<std::uint8_t, 13U> hkdf_salt{{
        0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0A,0x0B,0x0C
    }};
    constexpr std::array<std::uint8_t, 10U> hkdf_info{{
        0xF0,0xF1,0xF2,0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,0xF9
    }};
    constexpr std::array<std::uint8_t, 32U> expected_hkdf{{
        0x3C,0xB2,0x5F,0x25,0xFA,0xAC,0xD5,0x7A,0x90,0x43,0x4F,0x64,0xD0,0x36,0x2F,0x2A,
        0x2D,0x2D,0x0A,0x90,0xCF,0x1A,0x5A,0x4C,0x5D,0xB0,0x2D,0x56,0xEC,0xC4,0xC5,0xBF
    }};
    ASSERT_TRUE(MbedTlsCrypto::hkdf_sha256(
        ikm.data(), ikm.size(), hkdf_salt.data(), hkdf_salt.size(),
        hkdf_info.data(), hkdf_info.size(), output.data()));
    EXPECT_EQ(output, expected_hkdf);
}

TEST(WifiLinkProtocol, MatchesAndroidCrossLanguageGoldenVectors)
{
    SessionFixture fixture;
    ASSERT_TRUE(fixture.valid);
    constexpr std::array<std::uint8_t, 32U> expected_pairing_key{{
        0xCC,0x55,0x82,0xEC,0xF3,0xC2,0x6F,0x5D,0x57,0x80,0x2C,0x68,0xCA,0xF0,0xD6,0x4E,
        0xA5,0x4D,0xB4,0x07,0x36,0xB0,0x2C,0xF3,0xB3,0x9C,0x8F,0x96,0xFD,0xDA,0xC8,0xE7
    }};
    constexpr std::array<std::uint8_t, 32U> expected_client_proof{{
        0xBC,0xFC,0xF5,0xEC,0x5D,0x8D,0x0E,0x2F,0x54,0x6E,0x09,0x7A,0xDC,0x2E,0x05,0xAA,
        0xC7,0x02,0x1B,0x41,0x97,0xE8,0xBE,0x11,0x6F,0x6F,0x8C,0x07,0x63,0x9B,0xB7,0x37
    }};
    constexpr std::array<std::uint8_t, 32U> expected_session_key{{
        0x8F,0xAA,0x92,0x42,0x57,0x3C,0x0A,0xC5,0x49,0xAE,0x59,0x4D,0x5A,0x73,0x6F,0x62,
        0xD2,0x4B,0xE3,0x14,0x1D,0xF3,0x8D,0xC7,0x57,0x35,0x69,0xF5,0xF0,0x88,0x0B,0x62
    }};
    constexpr std::array<std::uint8_t, 32U> expected_server_proof{{
        0xFC,0x3D,0xB3,0x6C,0x70,0xB1,0xE4,0x2C,0xD2,0x7F,0xD8,0x46,0xAB,0xD8,0x38,0x21,
        0x47,0x4B,0x7D,0x3E,0x89,0xB1,0xD1,0x05,0xA9,0x2B,0x27,0xD5,0xEF,0x9B,0x4B,0x8C
    }};
    EXPECT_EQ(fixture.pairing_key, expected_pairing_key);
    EXPECT_EQ(fixture.response.client_proof, expected_client_proof);
    EXPECT_EQ(fixture.session_key, expected_session_key);
    EXPECT_EQ(fixture.server_proof, expected_server_proof);
    EXPECT_EQ(fixture.challenge.session_id, 0x21222324U);

    HmacAuthenticator authenticator;
    std::array<std::uint8_t, kSha256Size> proof{};
    ASSERT_TRUE(SessionHandshake::establish(
        fixture.pairing_key, fixture.challenge, fixture.response,
        authenticator, proof));
    ProtocolCodec codec(42U, fixture.challenge.session_id, authenticator);
    std::array<std::uint8_t, kMaxPacketSize> packet{};
    std::size_t packet_length = 0U;
    ASSERT_TRUE(codec.encode(
        1U, PacketType::StartControl, nullptr, 0U,
        packet.data(), packet.size(), packet_length));
    constexpr std::array<std::uint8_t, 36U> expected_packet{{
        0x53,0x48,0x01,0x05,0x00,0x00,0x00,0x2A,0x21,0x22,0x23,0x24,0x00,0x00,0x00,0x01,
        0x00,0x00,0x9A,0x4E,0x5D,0x16,0xBF,0x9B,0x24,0x4C,0x77,0x0D,0x54,0x3E,0x7E,0x23,
        0xF7,0x78,0x4A,0x78
    }};
    ASSERT_EQ(packet_length, expected_packet.size());
    for (std::size_t i = 0U; i < expected_packet.size(); ++i) {
        EXPECT_EQ(packet[i], expected_packet[i]) << "byte " << i;
    }
}

TEST(WifiLinkHandshake, ReusesWifiPassphraseAndAuthenticatesBothTranscriptSides)
{
    SessionFixture fixture;
    ASSERT_TRUE(fixture.valid);
    EXPECT_NE(fixture.challenge.session_id, 0U);

    auto bad_response = fixture.response;
    bad_response.client_proof[0] ^= 0x80U;
    std::array<std::uint8_t, kSha256Size> rejected_key{};
    std::array<std::uint8_t, kSha256Size> rejected_proof{};
    EXPECT_FALSE(SessionHandshake::verify_client(
        fixture.pairing_key, fixture.challenge, bad_response,
        rejected_key, rejected_proof));

    std::array<std::uint8_t, kSha256Size> wrong_device_key{};
    auto wrong_device = fixture.challenge.device_id;
    wrong_device[0] ^= 1U;
    constexpr std::uint8_t passphrase[] = "flight-controller-wifi";
    ASSERT_TRUE(PairingKey::derive_from_wifi_passphrase(
        passphrase, sizeof(passphrase) - 1U, wrong_device, wrong_device_key));
    EXPECT_NE(wrong_device_key, fixture.pairing_key);

    constexpr std::uint8_t short_password[] = "short";
    EXPECT_FALSE(PairingKey::derive_from_wifi_passphrase(
        short_password, sizeof(short_password) - 1U,
        fixture.challenge.device_id, wrong_device_key));
}

TEST(WifiLinkHandshake, EncodesChallengeAndCompletesOnlyWithValidClientProof)
{
    constexpr std::array<std::uint8_t, 6U> device{{9U,8U,7U,6U,5U,4U}};
    constexpr std::uint8_t passphrase[] = "flight-controller-wifi";
    std::array<std::uint8_t, kSha256Size> pairing_key{};
    ASSERT_TRUE(PairingKey::derive_from_wifi_passphrase(
        passphrase, sizeof(passphrase) - 1U, device, pairing_key));

    DeterministicRandom random;
    HmacAuthenticator authenticator;
    WifiLinkHandshakeServer server(random, device, pairing_key, authenticator);
    std::array<std::uint8_t, HandshakeCodec::kChallengeSize> challenge_frame{};
    ASSERT_TRUE(server.begin(challenge_frame.data(), challenge_frame.size()));

    AuthChallenge challenge{};
    ASSERT_TRUE(HandshakeCodec::decode_challenge(
        challenge_frame.data(), challenge_frame.size(), challenge));
    AuthResponse response{};
    response.client_id = 77U;
    response.client_nonce.fill(0x5AU);
    ASSERT_TRUE(SessionHandshake::build_client_proof(
        pairing_key, challenge, response.client_id,
        response.client_nonce, response.client_proof));

    std::array<std::uint8_t, HandshakeCodec::kResponseSize> response_frame{};
    ASSERT_TRUE(HandshakeCodec::encode_response(
        response, response_frame.data(), response_frame.size()));
    std::array<std::uint8_t, HandshakeCodec::kServerProofSize> proof_frame{};
    ASSERT_TRUE(server.complete(
        response_frame.data(), response_frame.size(),
        proof_frame.data(), proof_frame.size()));

    std::uint32_t session_id = 0U;
    std::array<std::uint8_t, kSha256Size> server_proof{};
    ASSERT_TRUE(HandshakeCodec::decode_server_proof(
        proof_frame.data(), proof_frame.size(), session_id, server_proof));
    EXPECT_EQ(server.client_id(), response.client_id);
    EXPECT_EQ(server.session_id(), session_id);
    EXPECT_EQ(session_id, challenge.session_id);
    EXPECT_TRUE(authenticator.valid());

    std::array<std::uint8_t, kSha256Size> client_session_key{};
    std::array<std::uint8_t, kSha256Size> expected_server_proof{};
    ASSERT_TRUE(SessionHandshake::verify_client(
        pairing_key, challenge, response,
        client_session_key, expected_server_proof));
    EXPECT_TRUE(SessionHandshake::verify_server(
        client_session_key, challenge, response, server_proof));
    EXPECT_EQ(server_proof, expected_server_proof);

    HmacAuthenticator rejected_authenticator;
    DeterministicRandom rejected_random;
    WifiLinkHandshakeServer rejected_server(
        rejected_random, device, pairing_key, rejected_authenticator);
    ASSERT_TRUE(rejected_server.begin(
        challenge_frame.data(), challenge_frame.size()));
    ASSERT_TRUE(HandshakeCodec::decode_challenge(
        challenge_frame.data(), challenge_frame.size(), challenge));
    response.client_proof[0] ^= 0x01U;
    ASSERT_TRUE(HandshakeCodec::encode_response(
        response, response_frame.data(), response_frame.size()));
    EXPECT_FALSE(rejected_server.complete(
        response_frame.data(), response_frame.size(),
        proof_frame.data(), proof_frame.size()));
    EXPECT_FALSE(rejected_authenticator.valid());
}

TEST(WifiLinkSession, UsesWrapSafeReplayProtectionAndSingleControlOwner)
{
    SessionFixture first;
    SessionFixture second(43U, 55U, 0xB0U);
    ASSERT_TRUE(first.valid);
    ASSERT_TRUE(second.valid);

    HmacAuthenticator first_auth;
    HmacAuthenticator second_auth;
    std::array<std::uint8_t, kSha256Size> first_server_proof{};
    std::array<std::uint8_t, kSha256Size> second_server_proof{};
    ASSERT_TRUE(SessionHandshake::establish(
        first.pairing_key, first.challenge, first.response,
        first_auth, first_server_proof));
    ASSERT_TRUE(SessionHandshake::establish(
        second.pairing_key, second.challenge, second.response,
        second_auth, second_server_proof));

    SessionManager sessions;
    EXPECT_TRUE(sessions.claim_control(42U, first.challenge.session_id));
    EXPECT_FALSE(sessions.claim_control(43U, second.challenge.session_id));
    EXPECT_TRUE(sessions.is_control_owner(42U, first.challenge.session_id));
    sessions.release_control(42U, first.challenge.session_id);
    EXPECT_TRUE(sessions.claim_control(43U, second.challenge.session_id));

    ProtocolCodec sender(42U, first.challenge.session_id, first_auth);
    ProtocolCodec receiver(42U, first.challenge.session_id, first_auth);
    std::array<std::uint8_t, kMaxPacketSize> wire{};
    std::size_t wire_length = 0U;
    ASSERT_TRUE(sender.encode(
        0xFFFFFFFEU, PacketType::Heartbeat, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    Packet packet{};
    EXPECT_EQ(receiver.decode(wire.data(), wire_length, packet), Status::Ok);
    ASSERT_TRUE(sender.encode(
        1U, PacketType::Heartbeat, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    EXPECT_EQ(receiver.decode(wire.data(), wire_length, packet), Status::Ok);
    EXPECT_EQ(receiver.decode(wire.data(), wire_length, packet), Status::Replay);

    ASSERT_TRUE(sender.encode(
        2U, PacketType::Heartbeat, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    // CRC is a fast transport-error check and is tested independently of HMAC.
    wire[kPacketHeaderSize] ^= 1U;
    EXPECT_EQ(receiver.decode(wire.data(), wire_length, packet), Status::CrcMismatch);
    wire[kPacketHeaderSize] ^= 1U;
    // A valid CRC with a modified HMAC tag still fails authentication.
    wire[wire_length - 1U] ^= 1U;
    EXPECT_EQ(receiver.decode(wire.data(), wire_length, packet), Status::Unauthenticated);
    wire[wire_length - 1U] ^= 1U;

    // A correctly checksummed/authenticated packet from another client is
    // rejected by the receiver's session binding before command dispatch.
    ProtocolCodec foreign_sender{43U, first.challenge.session_id, first_auth};
    ASSERT_TRUE(foreign_sender.encode(
        2U, PacketType::Heartbeat, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    EXPECT_EQ(receiver.decode(wire.data(), wire_length, packet), Status::NotOwner);
}

TEST(WifiLinkPayloads, ValidateManualControlAndVehicleCommands)
{
    ManualControlPayload manual{-1.0F, 0.25F, 1.0F, 0.75F};
    std::array<std::uint8_t, ManualControlCodec::kPayloadSize> manual_bytes{};
    ASSERT_TRUE(ManualControlCodec::encode(manual, manual_bytes.data()));
    ManualControlSetpoint decoded_manual{};
    ASSERT_TRUE(ManualControlCodec::decode(
        manual_bytes.data(), manual_bytes.size(), 1234U, 9U, decoded_manual));
    EXPECT_NEAR(decoded_manual.roll, -1.0F, 0.0001F);
    EXPECT_NEAR(decoded_manual.pitch, 0.25F, 0.0001F);
    EXPECT_NEAR(decoded_manual.yaw, 1.0F, 0.0001F);
    EXPECT_NEAR(decoded_manual.throttle, 0.75F, 0.0001F);
    EXPECT_EQ(decoded_manual.seq, 9U);
    EXPECT_FALSE(ManualControlCodec::encode(
        ManualControlPayload{0.0F, 0.0F, 0.0F, 1.1F}, manual_bytes.data()));

    VehicleCommand command{};
    command.command = VehicleCommandId::Takeoff;
    command.source_client_id = 42U;
    command.sequence = 12U;
    command.valid = true;
    for (float& parameter : command.param) parameter = 0.0F;
    command.param[0] = 1.25F;
    std::array<std::uint8_t, VehicleCommandCodec::kPayloadSize> command_bytes{};
    ASSERT_TRUE(VehicleCommandCodec::encode(command, command_bytes.data()));
    VehicleCommand decoded_command{};
    ASSERT_TRUE(VehicleCommandCodec::decode(
        command_bytes.data(), command_bytes.size(), 1234U, 42U, 12U,
        decoded_command));
    EXPECT_EQ(decoded_command.command, VehicleCommandId::Takeoff);
    EXPECT_EQ(decoded_command.source_client_id, 42U);
    EXPECT_FLOAT_EQ(decoded_command.param[0], 1.25F);
}

TEST(WifiLinkTelemetryBuilder, ClearsValidityForExpiredRangeAndSht30WithoutReusingOldValues)
{
    constexpr std::uint64_t now_us = 10000000U;
    shahbaz::msg::VehicleAirData air{};
    air.timestamp_sample = now_us - 1000U;
    air.baro_alt_rel_m = 4.25F;
    air.valid = true;

    shahbaz::msg::SensorCombined imu{};
    imu.timestamp_sample = now_us - 1000U;
    imu.valid_flags = 0x03U;
    imu.valid = true;
    imu.accel_m_s2[0] = 0.1F;
    imu.accel_m_s2[1] = -0.2F;
    imu.accel_m_s2[2] = 9.8F;
    imu.gyro_rad[0] = 0.01F;
    imu.gyro_rad[1] = 0.02F;
    imu.gyro_rad[2] = 0.03F;

    shahbaz::msg::DistanceSensor distance{};
    distance.timestamp_sample = now_us - 400000U;
    distance.current_distance_m = 1.2F;
    distance.min_distance_m = 0.1F;
    distance.max_distance_m = 2.0F;
    distance.signal_quality = 80U;
    distance.range_status = 0U;
    distance.valid = true;

    shahbaz::msg::SensorHygrometer hygrometer{};
    hygrometer.timestamp_sample = now_us - 2500000U;
    hygrometer.temperature_c = 24.0F;
    hygrometer.humidity_rh = 45.0F;
    hygrometer.valid = true;

    shahbaz::msg::LinkStatus link{};
    link.timestamp_sample = now_us - 1000U;
    link.rssi_dbm = -82;
    link.signal_quality = shahbaz::msg::SignalQuality::Critical;
    link.connected = true;
    link.heartbeat_valid = true;
    link.valid = true;

    const auto telemetry = TelemetrySnapshotBuilder::build(
        now_us, 37U, true, air, imu, distance, hygrometer, link);
    EXPECT_TRUE(telemetry.altitude_valid);
    EXPECT_TRUE(telemetry.barometer_valid);
    EXPECT_TRUE(telemetry.accel_valid);
    EXPECT_TRUE(telemetry.gyro_valid);
    EXPECT_FALSE(telemetry.distance_valid);
    EXPECT_FALSE(telemetry.sht30_valid);
    EXPECT_TRUE(telemetry.link_valid);
    EXPECT_EQ(telemetry.signal_quality, shahbaz::msg::SignalQuality::Critical);
    EXPECT_EQ(telemetry.flight_time_s, 37U);
    EXPECT_FLOAT_EQ(telemetry.altitude_m, 4.25F);

    distance.timestamp_sample = now_us - 1000U;
    const auto fresh_distance = TelemetrySnapshotBuilder::build(
        now_us, 37U, true, air, imu, distance, hygrometer, link);
    EXPECT_TRUE(fresh_distance.distance_valid);
    EXPECT_FALSE(fresh_distance.sht30_valid);

    link.timestamp_sample = now_us - 4000000U;
    const auto stale_link = TelemetrySnapshotBuilder::build(
        now_us, 37U, true, air, imu, distance, hygrometer, link);
    EXPECT_FALSE(stale_link.link_valid);
}

TEST(WifiLinkTelemetry, CarriesExplicitValidityFlagsAndRejectsOutOfRangeValues)
{
    TelemetrySnapshot telemetry{};
    telemetry.timestamp_us = 987654U;
    telemetry.altitude_m = 12.345F;
    telemetry.flight_time_s = 42U;
    telemetry.rssi_dbm = -58;
    telemetry.signal_quality = shahbaz::msg::SignalQuality::Good;
    telemetry.accel_m_s2 = {{0.1F, 0.2F, 9.8F}};
    telemetry.gyro_rad_s = {{0.01F, 0.02F, 0.03F}};
    telemetry.baro_altitude_m = 12.30F;
    telemetry.distance_m = 2.5F;
    telemetry.temperature_c = 24.5F;
    telemetry.humidity_percent = 48.0F;
    telemetry.altitude_valid = true;
    telemetry.flight_time_valid = true;
    telemetry.link_valid = true;
    telemetry.accel_valid = true;
    telemetry.gyro_valid = true;
    telemetry.barometer_valid = true;
    telemetry.distance_valid = true;
    telemetry.sht30_valid = true;

    std::array<std::uint8_t, TelemetryCodec::kWireSize> wire{};
    ASSERT_TRUE(TelemetryCodec::encode(telemetry, wire.data(), wire.size()));
    EXPECT_EQ(TelemetryCodec::validity_flags(wire.data(), wire.size()), 0x00FFU);
    EXPECT_EQ(wire[0], static_cast<std::uint8_t>('T'));
    EXPECT_EQ(wire[1], static_cast<std::uint8_t>('L'));

    telemetry.accel_m_s2[0] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(TelemetryCodec::encode(telemetry, wire.data(), wire.size()));
    telemetry.accel_valid = false;
    EXPECT_TRUE(TelemetryCodec::encode(telemetry, wire.data(), wire.size()));
    EXPECT_EQ(TelemetryCodec::validity_flags(wire.data(), wire.size()), 0x00F7U);
    telemetry.distance_valid = true;
    telemetry.distance_m = 100.0F;
    EXPECT_FALSE(TelemetryCodec::encode(telemetry, wire.data(), wire.size()));
}

TEST(WifiLinkEndpoint, SecondAuthenticatedClientCannotControlUntilOwnerReleases)
{
    SessionFixture first;
    SessionFixture second(43U, 55U, 0xB0U);
    ASSERT_TRUE(first.valid);
    ASSERT_TRUE(second.valid);

    HmacAuthenticator first_auth;
    HmacAuthenticator second_auth;
    std::array<std::uint8_t, kSha256Size> proof{};
    ASSERT_TRUE(SessionHandshake::establish(
        first.pairing_key, first.challenge, first.response, first_auth, proof));
    ASSERT_TRUE(SessionHandshake::establish(
        second.pairing_key, second.challenge, second.response, second_auth, proof));

    SessionManager sessions;
    ProtocolCodec first_sender(42U, first.challenge.session_id, first_auth);
    ProtocolCodec first_receiver(42U, first.challenge.session_id, first_auth);
    ProtocolCodec second_sender(43U, second.challenge.session_id, second_auth);
    ProtocolCodec second_receiver(43U, second.challenge.session_id, second_auth);

    MockWifiTransport first_transport;
    MockWifiTransport second_transport;
    MockPublisher first_publisher;
    MockPublisher second_publisher;
    HeartbeatMonitor first_heartbeat(100000U);
    HeartbeatMonitor second_heartbeat(100000U);
    WifiLinkEndpoint first_endpoint(
        first_transport, sessions, first_receiver, first_heartbeat, first_publisher);
    WifiLinkEndpoint second_endpoint(
        second_transport, sessions, second_receiver, second_heartbeat, second_publisher);

    std::array<std::uint8_t, kMaxPacketSize> wire{};
    std::size_t wire_length = 0U;

    // Authentication alone must not assert LinkStatus.connected or grant control.
    ASSERT_TRUE(first_sender.encode(
        1U, PacketType::StartControl, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    first_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(first_endpoint.poll(900U), Status::Unauthenticated);
    EXPECT_EQ(sessions.owner(), 0U);
    EXPECT_FALSE(first_publisher.link.connected);

    // A real authenticated heartbeat proves application-level liveness.
    ASSERT_TRUE(first_sender.encode(
        2U, PacketType::Heartbeat, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    first_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(first_endpoint.poll(1000U), Status::Ok);
    EXPECT_TRUE(first_publisher.link.connected);
    EXPECT_EQ(sessions.owner(), 0U);

    ASSERT_TRUE(first_sender.encode(
        3U, PacketType::StartControl, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    first_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(first_endpoint.poll(1050U), Status::Ok);
    EXPECT_EQ(sessions.owner(), 42U);
    EXPECT_TRUE(first_publisher.link.connected);

    // A second authenticated peer may heartbeat, but may not overwrite the
    // current owner's LinkStatus or obtain control.
    ASSERT_TRUE(second_sender.encode(
        1U, PacketType::Heartbeat, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    second_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(second_endpoint.poll(1100U), Status::Ok);
    EXPECT_EQ(second_publisher.link_count, 0U);

    ASSERT_TRUE(second_sender.encode(
        2U, PacketType::StartControl, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    second_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(second_endpoint.poll(1150U), Status::NotOwner);
    EXPECT_EQ(sessions.owner(), 42U);

    ManualControlPayload manual{0.1F, -0.2F, 0.3F, 0.6F};
    std::array<std::uint8_t, ManualControlCodec::kPayloadSize> manual_payload{};
    ASSERT_TRUE(ManualControlCodec::encode(manual, manual_payload.data()));
    ASSERT_TRUE(second_sender.encode(
        3U, PacketType::ManualControl, manual_payload.data(), manual_payload.size(),
        wire.data(), wire.size(), wire_length));
    second_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(second_endpoint.poll(1200U), Status::NotOwner);
    EXPECT_EQ(second_publisher.manual_count, 0U);

    ASSERT_TRUE(first_sender.encode(
        4U, PacketType::ManualControl, manual_payload.data(), manual_payload.size(),
        wire.data(), wire.size(), wire_length));
    first_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(first_endpoint.poll(1300U), Status::Ok);
    ASSERT_EQ(first_publisher.manual_count, 1U);
    EXPECT_NEAR(first_publisher.manual.throttle, 0.6F, 0.0001F);

    ASSERT_TRUE(first_sender.encode(
        5U, PacketType::StopControl, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    first_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(first_endpoint.poll(1400U), Status::Ok);
    EXPECT_EQ(sessions.owner(), 0U);
    EXPECT_TRUE(first_publisher.link.connected);

    ASSERT_TRUE(second_sender.encode(
        4U, PacketType::StartControl, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    second_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(second_endpoint.poll(1500U), Status::Ok);
    EXPECT_EQ(sessions.owner(), 43U);

    ASSERT_TRUE(second_sender.encode(
        5U, PacketType::ManualControl, manual_payload.data(), manual_payload.size(),
        wire.data(), wire.size(), wire_length));
    second_transport.queue(wire.data(), wire_length);
    EXPECT_EQ(second_endpoint.poll(1600U), Status::Ok);
    EXPECT_EQ(second_publisher.manual_count, 1U);

    TelemetrySnapshot telemetry{};
    telemetry.timestamp_us = 1700U;
    telemetry.altitude_valid = true;
    telemetry.altitude_m = 1.0F;
    EXPECT_EQ(second_endpoint.send_telemetry(6U, telemetry), Status::Ok);
    EXPECT_GT(second_transport.sent_length(), 0U);

    EXPECT_EQ(second_endpoint.poll(200000U), Status::Timeout);
    EXPECT_EQ(sessions.owner(), 0U);
    EXPECT_FALSE(second_auth.valid());
    second_transport.disconnect();
    EXPECT_EQ(second_endpoint.poll(200100U), Status::Disconnected);
}


TEST(WifiLinkEndpoint, CriticalRssiOnlyReportsWarningAndNeverSynthesizesLandCommand)
{
    SessionFixture fixture;
    ASSERT_TRUE(fixture.valid);
    HmacAuthenticator authenticator;
    std::array<std::uint8_t, kSha256Size> proof{};
    ASSERT_TRUE(SessionHandshake::establish(
        fixture.pairing_key, fixture.challenge, fixture.response,
        authenticator, proof));

    SessionManager sessions;
    ProtocolCodec sender(42U, fixture.challenge.session_id, authenticator);
    ProtocolCodec receiver(42U, fixture.challenge.session_id, authenticator);
    HeartbeatMonitor heartbeat;
    MockWifiTransport transport;
    transport.set_rssi(-90);
    MockPublisher publisher;
    WifiLinkEndpoint endpoint(transport, sessions, receiver, heartbeat, publisher);

    std::array<std::uint8_t, kMaxPacketSize> wire{};
    std::size_t wire_length = 0U;
    ASSERT_TRUE(sender.encode(
        1U, PacketType::Heartbeat, nullptr, 0U,
        wire.data(), wire.size(), wire_length));
    transport.queue(wire.data(), wire_length);
    EXPECT_EQ(endpoint.poll(1000U), Status::Ok);
    ASSERT_EQ(publisher.link_count, 1U);
    EXPECT_TRUE(publisher.link.connected);
    EXPECT_EQ(publisher.link.signal_quality, shahbaz::msg::SignalQuality::Critical);
    EXPECT_EQ(publisher.command_count, 0U);
    EXPECT_EQ(sessions.owner(), 0U);
}

TEST(WifiLinkHeartbeat, DefaultExpiryMatchesTheThreeSecondCommsLostBoundary)
{
    HeartbeatMonitor monitor;
    monitor.authenticated_heartbeat(1000U, 42U);
    EXPECT_TRUE(monitor.fresh(3001000U)); // Exactly 3,000,000 us old.
    EXPECT_FALSE(monitor.fresh(3001001U)); // More than three seconds old.
    const auto expired = monitor.status(3001001U, -80);
    EXPECT_FALSE(expired.connected);
    EXPECT_FALSE(expired.heartbeat_valid);
    EXPECT_EQ(expired.active_client_id, 0U);
    EXPECT_EQ(expired.signal_quality, shahbaz::msg::SignalQuality::Critical);
}

TEST(WifiLinkHeartbeat, ExpiresAndClassifiesRssi)
{
    HeartbeatMonitor monitor(100000U);
    monitor.authenticated_heartbeat(1000U, 42U);
    EXPECT_TRUE(monitor.fresh(50000U));
    auto link = monitor.status(50000U, -55);
    EXPECT_TRUE(link.connected);
    EXPECT_EQ(link.signal_quality, shahbaz::msg::SignalQuality::Good);

    link = monitor.status(200000U, -80);
    EXPECT_FALSE(link.connected);
    EXPECT_EQ(link.active_client_id, 0U);
    EXPECT_EQ(link.signal_quality, shahbaz::msg::SignalQuality::Critical);
    EXPECT_EQ(classify_rssi(-68), RssiClass::Weak);
}
} // namespace
