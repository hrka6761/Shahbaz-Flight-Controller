/**
 * @file wifi_credentials.hpp
 * @brief Hardware-independent validation for provisioned SoftAP/DTLS credentials.
 *
 * The passphrase is intentionally supplied by the provisioning layer. This
 * header never embeds or generates a credential. Provisioning must provide a
 * uniformly random ASCII passphrase; length checks alone cannot prove entropy.
 */
#pragma once

#include <cstddef>
#include <cstdint>

namespace shahbaz::platform {

struct WifiCredentialsView final {
    const char* ssid{nullptr};
    std::size_t ssid_length{0U};
    const char* passphrase{nullptr};
    std::size_t passphrase_length{0U};
    const char* device_id{nullptr};
    std::size_t device_id_length{0U};
};

[[nodiscard]] constexpr bool printable_ascii(const char value) noexcept
{
    const auto byte = static_cast<std::uint8_t>(value);
    return byte >= 0x20U && byte <= 0x7EU;
}

[[nodiscard]] constexpr bool visible_ascii(const char value) noexcept
{
    const auto byte = static_cast<std::uint8_t>(value);
    return byte >= 0x21U && byte <= 0x7EU;
}

/**
 * @brief Validate the input bounds required by WPA2-PSK and the PSK identity.
 *
 * A 32..63 byte visible-ASCII passphrase is required by this firmware profile.
 * The provisioning source must generate it using a cryptographically secure
 * random generator. This function does not claim to measure entropy.
 */
[[nodiscard]] inline bool valid_wifi_credentials(
    const WifiCredentialsView& credentials) noexcept
{
    if (credentials.ssid == nullptr || credentials.ssid_length == 0U ||
        credentials.ssid_length > 32U ||
        credentials.passphrase == nullptr ||
        credentials.passphrase_length < 32U ||
        credentials.passphrase_length > 63U ||
        credentials.device_id == nullptr ||
        credentials.device_id_length == 0U ||
        credentials.device_id_length > 48U) {
        return false;
    }

    for (std::size_t i = 0U; i < credentials.ssid_length; ++i) {
        if (!printable_ascii(credentials.ssid[i])) {
            return false;
        }
    }

    for (std::size_t i = 0U; i < credentials.passphrase_length; ++i) {
        if (!visible_ascii(credentials.passphrase[i])) {
            return false;
        }
    }

    for (std::size_t i = 0U; i < credentials.device_id_length; ++i) {
        const auto value = static_cast<std::uint8_t>(credentials.device_id[i]);
        const bool alphanumeric =
            (value >= static_cast<std::uint8_t>('a') &&
             value <= static_cast<std::uint8_t>('z')) ||
            (value >= static_cast<std::uint8_t>('A') &&
             value <= static_cast<std::uint8_t>('Z')) ||
            (value >= static_cast<std::uint8_t>('0') &&
             value <= static_cast<std::uint8_t>('9'));
        if (!alphanumeric && value != static_cast<std::uint8_t>('-') &&
            value != static_cast<std::uint8_t>('_') &&
            value != static_cast<std::uint8_t>('.')) {
            return false;
        }
    }
    return true;
}

} // namespace shahbaz::platform
