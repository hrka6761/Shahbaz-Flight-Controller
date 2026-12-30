#include "EspI2cBus.hpp"

#include <limits>

#include "shahbaz/board_config.hpp"

namespace shahbaz::esp32s3 {

EspI2cBus::~EspI2cBus() { reset(); }

esp_err_t EspI2cBus::init(bool internal_pullups) noexcept
{
    if (bus_ != nullptr) return ESP_ERR_INVALID_STATE;
    i2c_master_bus_config_t bus_config{};
    bus_config.i2c_port = I2C_NUM_0;
    bus_config.sda_io_num = static_cast<gpio_num_t>(board::Pins::kI2cSda);
    bus_config.scl_io_num = static_cast<gpio_num_t>(board::Pins::kI2cScl);
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = internal_pullups;
    esp_err_t error = i2c_new_master_bus(&bus_config, &bus_);
    if (error != ESP_OK) return error;

    for (std::size_t i = 0; i < devices_.size(); ++i) {
        i2c_device_config_t config{};
        config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        config.device_address = kAddresses[i];
        config.scl_speed_hz = 100000U;
        error = i2c_master_bus_add_device(bus_, &config, &devices_[i]);
        if (error != ESP_OK) {
            reset();
            return error;
        }
    }
    return ESP_OK;
}

platform::I2cStatus EspI2cBus::write(std::uint8_t address, const std::uint8_t* data,
                                      std::size_t length, std::uint32_t timeout_us) noexcept
{
    const auto handle = device(address);
    if (handle == nullptr || data == nullptr || length == 0U || timeout_us == 0U)
        return platform::I2cStatus::InvalidArgument;
    return status(i2c_master_transmit(handle, data, length, timeout_ms(timeout_us)));
}

platform::I2cStatus EspI2cBus::read(std::uint8_t address, std::uint8_t* data,
                                     std::size_t length, std::uint32_t timeout_us) noexcept
{
    const auto handle = device(address);
    if (handle == nullptr || data == nullptr || length == 0U || timeout_us == 0U)
        return platform::I2cStatus::InvalidArgument;
    return status(i2c_master_receive(handle, data, length, timeout_ms(timeout_us)));
}

platform::I2cStatus EspI2cBus::write_read(std::uint8_t address, const std::uint8_t* tx_data,
                                           std::size_t tx_length, std::uint8_t* rx_data,
                                           std::size_t rx_length, std::uint32_t timeout_us) noexcept
{
    const auto handle = device(address);
    if (handle == nullptr || tx_data == nullptr || tx_length == 0U || rx_data == nullptr ||
        rx_length == 0U || timeout_us == 0U)
        return platform::I2cStatus::InvalidArgument;
    return status(i2c_master_transmit_receive(handle, tx_data, tx_length, rx_data, rx_length,
                                               timeout_ms(timeout_us)));
}

i2c_master_dev_handle_t EspI2cBus::device(std::uint8_t address) const noexcept
{
    for (std::size_t i = 0; i < kAddresses.size(); ++i)
        if (kAddresses[i] == address) return devices_[i];
    return nullptr;
}

int EspI2cBus::timeout_ms(std::uint32_t timeout_us) noexcept
{
    const std::uint64_t milliseconds =
        (static_cast<std::uint64_t>(timeout_us) + 999U) / 1000U;
    const auto maximum = static_cast<std::uint64_t>(std::numeric_limits<int>::max());
    return static_cast<int>(milliseconds > maximum ? maximum : milliseconds);
}

platform::I2cStatus EspI2cBus::status(esp_err_t error) noexcept
{
    if (error == ESP_OK) return platform::I2cStatus::Ok;
    if (error == ESP_ERR_NOT_FOUND) return platform::I2cStatus::Nack;
    if (error == ESP_ERR_TIMEOUT) return platform::I2cStatus::Timeout;
    if (error == ESP_ERR_INVALID_ARG) return platform::I2cStatus::InvalidArgument;
    return platform::I2cStatus::BusError;
}

void EspI2cBus::reset() noexcept
{
    for (auto& device_handle : devices_) {
        if (device_handle != nullptr) {
            (void)i2c_master_bus_rm_device(device_handle);
            device_handle = nullptr;
        }
    }
    if (bus_ != nullptr) {
        (void)i2c_del_master_bus(bus_);
        bus_ = nullptr;
    }
}

} // namespace shahbaz::esp32s3
