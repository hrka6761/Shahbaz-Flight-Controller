/**
 * @file Crc.hpp
 * @brief SHT30 CRC-8 and CRC-16/CCITT-FALSE checksums over fixed byte ranges.
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace shahbaz::system {

/** @brief SHT3x CRC-8: polynomial 0x31, init 0xFF, no reflection or final XOR. */
[[nodiscard]] constexpr std::uint8_t crc8_sht30(
    const std::uint8_t* data,
    const std::size_t length) noexcept
{
    std::uint8_t crc = 0xFFU;
    if (data == nullptr) {
        return crc;
    }
    for (std::size_t index = 0U; index < length; ++index) {
        crc ^= data[index];
        for (std::uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x80U) != 0U ? static_cast<std::uint8_t>((crc << 1U) ^ 0x31U)
                                      : static_cast<std::uint8_t>(crc << 1U);
        }
    }
    return crc;
}

/** @brief CRC-16/CCITT-FALSE: polynomial 0x1021, init 0xFFFF, no reflection/final XOR. */
[[nodiscard]] constexpr std::uint16_t crc16_ccitt(
    const std::uint8_t* data,
    const std::size_t length,
    const std::uint16_t initial = 0xFFFFU) noexcept
{
    std::uint16_t crc = initial;
    if (data == nullptr) {
        return crc;
    }
    for (std::size_t index = 0U; index < length; ++index) {
        crc ^= static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[index]) << 8U);
        for (std::uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U ? static_cast<std::uint16_t>((crc << 1U) ^ 0x1021U)
                                       : static_cast<std::uint16_t>(crc << 1U);
        }
    }
    return crc;
}

} // namespace shahbaz::system
