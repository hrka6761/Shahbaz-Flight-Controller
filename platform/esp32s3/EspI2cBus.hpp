#pragma once

#include <array>
#include <cstdint>

#include "driver/i2c_master.h"
#include "shahbaz/platform/i2c_bus.hpp"

namespace shahbaz::esp32s3 {

/** One IDF master bus with fixed handles for four sensors and alternate address straps. Task context only. */
class EspI2cBus final : public platform::I2cBus {
public:
    EspI2cBus() = default;
    ~EspI2cBus() override;
    EspI2cBus(const EspI2cBus&) = delete;
    EspI2cBus& operator=(const EspI2cBus&) = delete;

    [[nodiscard]] esp_err_t init(bool internal_pullups = false) noexcept;
    platform::I2cStatus write(std::uint8_t address, const std::uint8_t* data,
                              std::size_t length, std::uint32_t timeout_us) noexcept override;
    platform::I2cStatus read(std::uint8_t address, std::uint8_t* data,
                             std::size_t length, std::uint32_t timeout_us) noexcept override;
    platform::I2cStatus write_read(std::uint8_t address, const std::uint8_t* tx_data,
                                   std::size_t tx_length, std::uint8_t* rx_data,
                                   std::size_t rx_length, std::uint32_t timeout_us) noexcept override;

private:
    static constexpr std::array<std::uint8_t, 6> kAddresses{{
        0x68U, 0x77U, 0x76U, 0x29U, 0x44U, 0x45U
    }};
    [[nodiscard]] i2c_master_dev_handle_t device(std::uint8_t address) const noexcept;
    static int timeout_ms(std::uint32_t timeout_us) noexcept;
    static platform::I2cStatus status(esp_err_t error) noexcept;
    void reset() noexcept;

    i2c_master_bus_handle_t bus_{nullptr};
    std::array<i2c_master_dev_handle_t, kAddresses.size()> devices_{};
};

} // namespace shahbaz::esp32s3
