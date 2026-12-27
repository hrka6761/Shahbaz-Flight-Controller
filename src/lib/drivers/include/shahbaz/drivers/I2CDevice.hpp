/** @file I2CDevice.hpp @brief Common register helpers for fixed-address I2C devices. */
#pragma once
#include <cstddef>
#include <cstdint>
#include "shahbaz/platform/i2c_bus.hpp"
namespace shahbaz::drivers {
class I2CDevice final {
public:
    I2CDevice(platform::I2cBus& bus, std::uint8_t address, std::uint32_t timeout_us=10000U) noexcept : bus_(bus), address_(address), timeout_us_(timeout_us) {}
    [[nodiscard]] platform::I2cStatus write_command(std::uint8_t command) noexcept { return record(bus_.write(address_,&command,1U,timeout_us_)); }
    [[nodiscard]] platform::I2cStatus write_reg(std::uint8_t reg, std::uint8_t value) noexcept { const std::uint8_t data[2]{reg,value}; return record(bus_.write(address_,data,2U,timeout_us_)); }
    [[nodiscard]] platform::I2cStatus read_reg(std::uint8_t reg, std::uint8_t& value) noexcept { return read_regs(reg,&value,1U); }
    [[nodiscard]] platform::I2cStatus read_regs(std::uint8_t reg, std::uint8_t* out, std::size_t n) noexcept { if(out==nullptr||n==0U)return platform::I2cStatus::InvalidArgument; return record(bus_.write_read(address_,&reg,1U,out,n,timeout_us_)); }
    [[nodiscard]] std::uint32_t error_count() const noexcept { return errors_; }
    [[nodiscard]] std::uint8_t address() const noexcept { return address_; }
private:
    platform::I2cStatus record(platform::I2cStatus s) noexcept { if(s!=platform::I2cStatus::Ok)++errors_; return s; }
    platform::I2cBus& bus_; std::uint8_t address_; std::uint32_t timeout_us_; std::uint32_t errors_{0U};
};
} // namespace shahbaz::drivers
