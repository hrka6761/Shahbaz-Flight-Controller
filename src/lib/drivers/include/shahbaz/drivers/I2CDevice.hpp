/**
 * @file I2CDevice.hpp
 * @brief Allocation-free register helpers and identity for an I2C device.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>

#include "shahbaz/platform/i2c_bus.hpp"

namespace shahbaz::drivers {

/** @brief Physical bus category used by the lightweight device identifier. */
enum class DeviceBusType : std::uint8_t {
    I2c = 0U
};

/**
 * @brief Compact, stable identity for a sensor or peripheral.
 *
 * The address is an unshifted 7-bit I2C address. devtype is supplied by the
 * device driver to distinguish devices that share the same bus address.
 */
struct DeviceId final {
    DeviceBusType bus_type{DeviceBusType::I2c};
    std::uint8_t addr{0U};
    std::uint8_t devtype{0U};
};

/**
 * @brief Register-level access to one fixed-address I2C device.
 *
 * All operations use the configured finite timeout. error_count() counts
 * failed bus transactions; invalid arguments rejected before a transaction
 * do not increment the counter.
 */
class I2CDevice final {
public:
    explicit I2CDevice(
        platform::I2cBus& bus,
        const DeviceId device_id,
        const std::uint32_t timeout_us = 10000U) noexcept
        : bus_(bus), device_id_(device_id), timeout_us_(timeout_us)
    {
    }

    /** @brief Compatibility overload for callers that only provide an address. */
    explicit I2CDevice(
        platform::I2cBus& bus,
        const std::uint8_t address,
        const std::uint32_t timeout_us = 10000U) noexcept
        : I2CDevice(bus, DeviceId{DeviceBusType::I2c, address, 0U}, timeout_us)
    {
    }

    [[nodiscard]] platform::I2cStatus write_command(const std::uint8_t command) noexcept
    {
        return record(bus_.write(device_id_.addr, &command, 1U, timeout_us_));
    }

    [[nodiscard]] platform::I2cStatus write_reg(
        const std::uint8_t reg,
        const std::uint8_t value) noexcept
    {
        const std::uint8_t data[2U]{reg, value};
        return record(bus_.write(device_id_.addr, data, 2U, timeout_us_));
    }

    [[nodiscard]] platform::I2cStatus read_reg(
        const std::uint8_t reg,
        std::uint8_t& value) noexcept
    {
        return read_regs(reg, &value, 1U);
    }

    [[nodiscard]] platform::I2cStatus read_regs(
        const std::uint8_t reg,
        std::uint8_t* const out,
        const std::size_t length) noexcept
    {
        if (out == nullptr || length == 0U) {
            return platform::I2cStatus::InvalidArgument;
        }

        return record(bus_.write_read(
            device_id_.addr, &reg, 1U, out, length, timeout_us_));
    }

    [[nodiscard]] const DeviceId& device_id() const noexcept
    {
        return device_id_;
    }

    [[nodiscard]] std::uint8_t address() const noexcept
    {
        return device_id_.addr;
    }

    [[nodiscard]] std::uint32_t error_count() const noexcept
    {
        return errors_;
    }

private:
    [[nodiscard]] platform::I2cStatus record(const platform::I2cStatus status) noexcept
    {
        if (status != platform::I2cStatus::Ok &&
            errors_ != std::numeric_limits<std::uint32_t>::max()) {
            ++errors_;
        }
        return status;
    }

    platform::I2cBus& bus_;
    DeviceId device_id_;
    std::uint32_t timeout_us_;
    std::uint32_t errors_{0U};
};

} // namespace shahbaz::drivers
