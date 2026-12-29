/**
 * @file SHT30.hpp
 * @brief Sensirion SHT30 single-shot measurement and CRC-checked decode.
 *
 * The driver issues the high-repeatability, no-clock-stretching command. The
 * caller owns the conversion wait (normally SHT30WorkItem); this class never
 * sleeps or waits for the measurement to finish.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>

#include "messages.hpp"
#include "shahbaz/platform/i2c_bus.hpp"
#include "shahbaz/system/Crc.hpp"

namespace shahbaz::drivers::sht30 {

enum class Status : std::uint8_t {
    Ok,
    BusError,
    CrcError,
    InvalidArgument,
    ScheduleError,
    NotInitialized
};

struct Conversion final {
    float temperature_c{0.0F};
    float humidity_rh{0.0F};
    bool valid{false};
};

class SHT30 final {
public:
    static constexpr std::uint8_t kDefaultAddress = 0x44U;
    static constexpr std::uint8_t kAlternateAddress = 0x45U;
    static constexpr std::uint8_t kCommandMsb = 0x24U;
    static constexpr std::uint8_t kCommandLsb = 0x00U;
    static constexpr std::uint32_t kHighRepeatabilityMaxConversionUs = 15000U;
    static constexpr std::size_t kResponseSize = 6U;
    static constexpr std::uint32_t kDefaultTimeoutUs = 10000U;

    explicit SHT30(
        platform::I2cBus& bus,
        const std::uint8_t address = kDefaultAddress,
        const std::uint32_t timeout_us = kDefaultTimeoutUs) noexcept
        : bus_(bus),
          address_(address),
          timeout_us_(timeout_us),
          configuration_valid_(is_supported_address(address) && timeout_us != 0U)
    {
    }

    SHT30(const SHT30&) = delete;
    SHT30& operator=(const SHT30&) = delete;

    [[nodiscard]] static constexpr bool is_supported_address(
        const std::uint8_t address) noexcept
    {
        return address == kDefaultAddress || address == kAlternateAddress;
    }

    [[nodiscard]] static constexpr std::uint32_t conversion_delay_us() noexcept
    {
        return kHighRepeatabilityMaxConversionUs;
    }

    /** @brief Issue 0x2400: high repeatability, single shot, clock stretching disabled. */
    [[nodiscard]] Status start_measurement() noexcept
    {
        if (!configuration_valid_) {
            return Status::InvalidArgument;
        }

        constexpr std::uint8_t command[2U]{kCommandMsb, kCommandLsb};
        if (bus_.write(address_, command, sizeof(command), timeout_us_) !=
            platform::I2cStatus::Ok) {
            increment_error_count();
            return Status::BusError;
        }
        return Status::Ok;
    }

    /**
     * @brief Read the six-byte response and validate both CRC bytes before conversion.
     * @param sample_time_us Monotonic time at which the measurement command was sent.
     */
    [[nodiscard]] Status read(
        msg::SensorHygrometer& output,
        const std::uint64_t sample_time_us) noexcept
    {
        output = msg::SensorHygrometer{};
        if (!configuration_valid_) {
            return Status::InvalidArgument;
        }

        std::uint8_t bytes[kResponseSize]{};
        if (bus_.read(address_, bytes, sizeof(bytes), timeout_us_) !=
            platform::I2cStatus::Ok) {
            increment_error_count();
            return Status::BusError;
        }

        const Status status = decode(bytes, sample_time_us, output);
        if (status != Status::Ok) {
            increment_error_count();
        }
        return status;
    }

    /** @brief Decode and CRC-check one complete six-byte SHT3x data frame. */
    [[nodiscard]] static Status decode(
        const std::uint8_t* const bytes,
        const std::uint64_t sample_time_us,
        msg::SensorHygrometer& output) noexcept
    {
        output = msg::SensorHygrometer{};
        if (bytes == nullptr) {
            return Status::InvalidArgument;
        }

        const std::uint8_t temperature_crc = system::crc8_sht30(bytes, 2U);
        const std::uint8_t humidity_crc = system::crc8_sht30(bytes + 3U, 2U);
        if (temperature_crc != bytes[2U] || humidity_crc != bytes[5U]) {
            return Status::CrcError;
        }

        const std::uint16_t raw_temperature = static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(bytes[0U]) << 8U) |
            static_cast<std::uint16_t>(bytes[1U]));
        const std::uint16_t raw_humidity = static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(bytes[3U]) << 8U) |
            static_cast<std::uint16_t>(bytes[4U]));

        output.timestamp = sample_time_us;
        output.timestamp_sample = sample_time_us;
        output.temperature_c =
            -45.0F + (175.0F * static_cast<float>(raw_temperature) / 65535.0F);
        output.humidity_rh =
            100.0F * static_cast<float>(raw_humidity) / 65535.0F;
        output.valid = true;
        return Status::Ok;
    }

    [[nodiscard]] std::uint8_t address() const noexcept { return address_; }
    [[nodiscard]] bool configuration_valid() const noexcept { return configuration_valid_; }
    [[nodiscard]] std::uint32_t error_count() const noexcept { return errors_; }

private:
    void increment_error_count() noexcept
    {
        if (errors_ != std::numeric_limits<std::uint32_t>::max()) {
            ++errors_;
        }
    }

    platform::I2cBus& bus_;
    std::uint8_t address_;
    std::uint32_t timeout_us_;
    bool configuration_valid_{false};
    std::uint32_t errors_{0U};
};

} // namespace shahbaz::drivers::sht30
