/**
 * @file i2c_bus.hpp
 * @brief Allocation-free I2C transaction contract with explicit timeout status.
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace shahbaz::platform {

enum class I2cStatus : std::uint8_t { Ok, Nack, Timeout, InvalidArgument, BusError };

/** @brief Address is an unshifted 7-bit I2C address; timeout_us is a wall-clock limit. */
class I2cBus {
public:
    virtual ~I2cBus() = default;
    virtual I2cStatus write(
        std::uint8_t address,
        const std::uint8_t* data,
        std::size_t length,
        std::uint32_t timeout_us) noexcept = 0;
    virtual I2cStatus read(
        std::uint8_t address,
        std::uint8_t* data,
        std::size_t length,
        std::uint32_t timeout_us) noexcept = 0;
    virtual I2cStatus write_read(
        std::uint8_t address,
        const std::uint8_t* tx_data,
        std::size_t tx_length,
        std::uint8_t* rx_data,
        std::size_t rx_length,
        std::uint32_t timeout_us) noexcept = 0;
};

} // namespace shahbaz::platform
