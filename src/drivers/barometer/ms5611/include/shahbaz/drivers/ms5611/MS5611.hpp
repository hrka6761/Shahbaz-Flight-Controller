/**
 * @file MS5611.hpp
 * @brief Nonblocking-command MS5611 driver and datasheet compensation.
 *
 * Conversion waits are owned by the caller (normally MS5611WorkItem); this
 * class never sleeps. Pressure is returned in Pa and temperature in degrees C.
 */
#pragma once

#include <array>
#include <cstdint>

#include "shahbaz/drivers/I2CDevice.hpp"

namespace shahbaz::drivers::ms5611 {

enum class Status : std::uint8_t {
    Ok,
    BusError,
    BadCrc,
    InvalidData,
    Busy,
    NotInitialized,
    ScheduleError
};

enum class Oversampling : std::uint8_t {
    Osr256 = 0U,
    Osr512 = 2U,
    Osr1024 = 4U,
    Osr2048 = 6U,
    Osr4096 = 8U
};

struct Reading final {
    float pressure_pa{0.0F};
    float temperature_c{0.0F};
    bool valid{false};
};

class MS5611 final {
public:
    static constexpr std::uint8_t kDefaultAddress = 0x77U;
    static constexpr std::uint8_t kAlternateAddress = 0x76U;
    static constexpr std::uint8_t kResetCommand = 0x1EU;
    static constexpr std::uint8_t kAdcReadCommand = 0x00U;
    static constexpr std::uint32_t kResetDelayUs = 3000U;

    explicit MS5611(
        platform::I2cBus& bus,
        const std::uint8_t address = kDefaultAddress) noexcept
        : device_(bus, address)
    {
    }

    MS5611(const MS5611&) = delete;
    MS5611& operator=(const MS5611&) = delete;

    /** @brief Issue reset; the caller must wait at least kResetDelayUs before read_prom(). */
    [[nodiscard]] Status reset() noexcept
    {
        prom_valid_ = false;
        d2_ = 0U;
        prom_.fill(0U);
        return device_.write_command(kResetCommand) == platform::I2cStatus::Ok
            ? Status::Ok
            : Status::BusError;
    }

    /**
     * @brief Read all PROM words and validate CRC-4.
     *
     * Call only after power-up or reset loading time has elapsed. The method
     * commits calibration atomically: a partial, corrupt, or empty PROM is
     * never exposed as valid.
     */
    [[nodiscard]] Status read_prom() noexcept
    {
        prom_valid_ = false;
        d2_ = 0U;
        std::array<std::uint16_t, 8U> candidate{};
        for (std::size_t i = 0U; i < candidate.size(); ++i) {
            std::uint8_t bytes[2U]{};
            const auto command = static_cast<std::uint8_t>(0xA0U + 2U * i);
            if (device_.read_regs(command, bytes, 2U) != platform::I2cStatus::Ok) {
                prom_.fill(0U);
                return Status::BusError;
            }
            candidate[i] = static_cast<std::uint16_t>(
                (static_cast<std::uint16_t>(bytes[0U]) << 8U) |
                static_cast<std::uint16_t>(bytes[1U]));
        }

        if (crc4(candidate) != static_cast<std::uint8_t>(candidate[7U] & 0x0FU)) {
            prom_.fill(0U);
            return Status::BadCrc;
        }
        for (std::size_t i = 1U; i <= 6U; ++i) {
            if (candidate[i] == 0U || candidate[i] == 0xFFFFU) {
                prom_.fill(0U);
                return Status::InvalidData;
            }
        }

        prom_ = candidate;
        prom_valid_ = true;
        return Status::Ok;
    }

    /** @brief Compatibility probe; reset timing must already have been observed. */
    [[nodiscard]] Status probe() noexcept
    {
        return read_prom();
    }

    /** @brief Compute the PROM CRC-4 nibble using the datasheet polynomial. */
    [[nodiscard]] static std::uint8_t crc4(std::array<std::uint16_t, 8U> prom) noexcept
    {
        prom[7U] &= 0xFF00U;
        std::uint16_t remainder = 0U;
        for (unsigned i = 0U; i < 16U; ++i) {
            const std::uint16_t word = prom[i >> 1U];
            remainder ^= (i & 1U) != 0U
                ? static_cast<std::uint16_t>(word & 0x00FFU)
                : static_cast<std::uint16_t>(word >> 8U);
            for (unsigned bit = 0U; bit < 8U; ++bit) {
                remainder = (remainder & 0x8000U) != 0U
                    ? static_cast<std::uint16_t>((remainder << 1U) ^ 0x3000U)
                    : static_cast<std::uint16_t>(remainder << 1U);
            }
        }
        return static_cast<std::uint8_t>((remainder >> 12U) & 0x0FU);
    }

    /** @brief Maximum datasheet conversion time plus scheduling margin, in microseconds. */
    [[nodiscard]] static constexpr std::uint32_t conversion_delay_us(
        const Oversampling oversampling) noexcept
    {
        switch (oversampling) {
        case Oversampling::Osr256: return 700U;   // Datasheet max 0.60 ms.
        case Oversampling::Osr512: return 1300U;  // Datasheet max 1.17 ms.
        case Oversampling::Osr1024: return 2500U; // Datasheet max 2.28 ms.
        case Oversampling::Osr2048: return 5000U; // Datasheet max 4.54 ms.
        case Oversampling::Osr4096: return 9500U; // Datasheet max 9.04 ms.
        }
        return 0U;
    }

    [[nodiscard]] static constexpr std::uint8_t temperature_command(
        const Oversampling oversampling) noexcept
    {
        return static_cast<std::uint8_t>(0x50U | static_cast<std::uint8_t>(oversampling));
    }

    [[nodiscard]] static constexpr std::uint8_t pressure_command(
        const Oversampling oversampling) noexcept
    {
        return static_cast<std::uint8_t>(0x40U | static_cast<std::uint8_t>(oversampling));
    }

    [[nodiscard]] Status start_temperature(
        const Oversampling oversampling = Oversampling::Osr1024) noexcept
    {
        return start_conversion(temperature_command(oversampling));
    }

    [[nodiscard]] Status start_pressure(
        const Oversampling oversampling = Oversampling::Osr1024) noexcept
    {
        return start_conversion(pressure_command(oversampling));
    }

    /**
     * @brief Read the 24-bit ADC register after the selected conversion delay.
     * @note This sends ADC_READ (0x00) and reads three bytes in one I2C transaction.
     */
    [[nodiscard]] Status read_adc(std::uint32_t& value) noexcept
    {
        value = 0U;
        if (!prom_valid_) {
            return Status::NotInitialized;
        }
        std::uint8_t bytes[3U]{};
        if (device_.read_regs(kAdcReadCommand, bytes, 3U) != platform::I2cStatus::Ok) {
            return Status::BusError;
        }
        value = (static_cast<std::uint32_t>(bytes[0U]) << 16U) |
                (static_cast<std::uint32_t>(bytes[1U]) << 8U) |
                static_cast<std::uint32_t>(bytes[2U]);
        if (value == 0U || value > 0xFFFFFFU) {
            value = 0U;
            return Status::InvalidData;
        }
        return Status::Ok;
    }

    void set_d2(const std::uint32_t value) noexcept
    {
        d2_ = value;
    }

    [[nodiscard]] Status calculate(const std::uint32_t d1, Reading& output) const noexcept
    {
        if (!prom_valid_) {
            output = Reading{};
            return Status::NotInitialized;
        }
        return calculate_compensation(prom_, d1, d2_, output);
    }

    [[nodiscard]] static Status calculate_compensation(
        const std::array<std::uint16_t, 8U>& prom,
        const std::uint32_t d1,
        const std::uint32_t d2,
        Reading& output) noexcept
    {
        output = Reading{};
        if (d1 == 0U || d2 == 0U || d1 > 0xFFFFFFU || d2 > 0xFFFFFFU) {
            return Status::InvalidData;
        }
        for (std::size_t i = 1U; i <= 6U; ++i) {
            if (prom[i] == 0U || prom[i] == 0xFFFFU) {
                return Status::InvalidData;
            }
        }

        const std::int64_t delta_temperature =
            static_cast<std::int64_t>(d2) -
            (static_cast<std::int64_t>(prom[5U]) * 256LL);
        std::int64_t temperature =
            2000LL + (delta_temperature * static_cast<std::int64_t>(prom[6U])) / 8388608LL;
        std::int64_t offset =
            (static_cast<std::int64_t>(prom[2U]) * 65536LL) +
            (static_cast<std::int64_t>(prom[4U]) * delta_temperature) / 128LL;
        std::int64_t sensitivity =
            (static_cast<std::int64_t>(prom[1U]) * 32768LL) +
            (static_cast<std::int64_t>(prom[3U]) * delta_temperature) / 256LL;

        std::int64_t temperature_correction = 0LL;
        std::int64_t offset_correction = 0LL;
        std::int64_t sensitivity_correction = 0LL;
        if (temperature < 2000LL) {
            const std::int64_t delta = temperature - 2000LL;
            temperature_correction = (delta_temperature * delta_temperature) / 2147483648LL;
            offset_correction = (5LL * delta * delta) / 2LL;
            sensitivity_correction = (5LL * delta * delta) / 4LL;
            if (temperature < -1500LL) {
                const std::int64_t cold_delta = temperature + 1500LL;
                offset_correction += 7LL * cold_delta * cold_delta;
                sensitivity_correction += (11LL * cold_delta * cold_delta) / 2LL;
            }
        }

        temperature -= temperature_correction;
        offset -= offset_correction;
        sensitivity -= sensitivity_correction;
        const std::int64_t pressure_centi_mbar =
            (((static_cast<std::int64_t>(d1) * sensitivity) / 2097152LL) - offset) / 32768LL;

        // The datasheet result is 0.01 mbar; numerically, that is one pascal.
        if (temperature < -4000LL || temperature > 8500LL ||
            pressure_centi_mbar < 1000LL || pressure_centi_mbar > 120000LL) {
            return Status::InvalidData;
        }

        output.pressure_pa = static_cast<float>(pressure_centi_mbar);
        output.temperature_c = static_cast<float>(temperature) * 0.01F;
        output.valid = true;
        return Status::Ok;
    }

    [[nodiscard]] bool initialized() const noexcept { return prom_valid_; }
    [[nodiscard]] std::uint8_t address() const noexcept { return device_.address(); }
    [[nodiscard]] std::uint32_t error_count() const noexcept { return device_.error_count(); }

private:
    [[nodiscard]] Status start_conversion(const std::uint8_t command) noexcept
    {
        if (!prom_valid_) {
            return Status::NotInitialized;
        }
        return device_.write_command(command) == platform::I2cStatus::Ok
            ? Status::Ok
            : Status::BusError;
    }

    I2CDevice device_;
    std::array<std::uint16_t, 8U> prom_{};
    std::uint32_t d2_{0U};
    bool prom_valid_{false};
};

} // namespace shahbaz::drivers::ms5611
