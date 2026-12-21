/**
 * @file wifi_transport.hpp
 * @brief Fixed-buffer Wi-Fi packet transport contract for the application link.
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace shahbaz::platform {

enum class WifiStatus : std::uint8_t { Ok, Timeout, Disconnected, BufferTooSmall, IoError };

/** @brief Transports opaque packets; framing/authentication belongs to wifi_link. */
class WifiTransport {
public:
    virtual ~WifiTransport() = default;
    virtual WifiStatus receive(
        std::uint8_t* buffer,
        std::size_t capacity,
        std::size_t& received_length,
        std::uint32_t timeout_us) noexcept = 0;
    virtual WifiStatus send(const std::uint8_t* data, std::size_t length) noexcept = 0;
    [[nodiscard]] virtual bool connected() const noexcept = 0;
    virtual WifiStatus client_rssi(std::int8_t& rssi_dbm) const noexcept = 0;
};

} // namespace shahbaz::platform
