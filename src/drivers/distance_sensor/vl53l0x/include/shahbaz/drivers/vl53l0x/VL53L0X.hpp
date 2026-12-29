/**
 * @file VL53L0X.hpp
 * @brief ST VL53L0X register driver, cut identification and incremental init.
 *
 * The initialization sequence follows the ST VL53L0X API reference flow.
 * Calls are bounded: initialization advances through finite I2C steps and
 * returns Busy while SPAD/reference calibration is still in progress.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "messages.hpp"
#include "shahbaz/drivers/I2CDevice.hpp"
#include "shahbaz/platform/gpio.hpp"

namespace shahbaz::drivers::vl53l0x {

enum class Status : std::uint8_t {
    Ok,
    Busy,
    BusError,
    WrongIdentity,
    UnsupportedRevision,
    InvalidData,
    InvalidStatus,
    OutOfRange,
    Stale,
    InvalidQuality,
    GpioError,
    NotInitialized
};

struct RangeReading final {
    std::uint16_t distance_mm{0U};
    std::uint16_t signal_rate_q9_7{0U};
    std::uint16_t ambient_rate_q9_7{0U};
    std::uint16_t effective_spad_count{0U};
    std::uint8_t device_status{0xFFU};
    std::uint8_t range_status{0xFFU};
    std::uint8_t quality{0U};
    bool valid{false};
};

class VL53L0X final {
public:
    static constexpr std::uint8_t kDefaultAddress = 0x29U;
    static constexpr std::uint8_t kModelIdRegister = 0xC0U;
    static constexpr std::uint8_t kModelId = 0xEEU;
    static constexpr std::uint8_t kModuleTypeRegister = 0xC1U;
    static constexpr std::uint8_t kModuleType = 0xAAU;
    static constexpr std::uint8_t kRevisionRegister = 0xC2U;
    static constexpr std::uint8_t kSupportedRevision = 0x10U;
    static constexpr std::uint8_t kResultRangeStatus = 0x14U;
    static constexpr std::uint8_t kResultInterruptStatus = 0x13U;
    static constexpr std::uint8_t kSystemInterruptClear = 0x0BU;
    static constexpr std::uint8_t kSystemRangeStart = 0x00U;
    static constexpr std::uint32_t kPollIntervalUs = 1000U;
    static constexpr std::uint32_t kInitStepDelayUs = 100U;
    static constexpr std::uint16_t kNoTargetDistanceMm = 8190U;
    static constexpr std::uint16_t kMinReturnSignalQ9_7 = 32U; // ST API default 0.25 MCPS.
    static constexpr std::uint8_t kMinimumValidQuality = 25U; // 0.25 MCPS normalized to [0,100].

    explicit VL53L0X(
        platform::I2cBus& bus,
        platform::Gpio* gpio = nullptr,
        const std::uint8_t xshut_pin = 13U,
        const std::uint8_t address = kDefaultAddress) noexcept
        : device_(bus, address), gpio_(gpio), xshut_pin_(xshut_pin)
    {
    }

    VL53L0X(const VL53L0X&) = delete;
    VL53L0X& operator=(const VL53L0X&) = delete;

    [[nodiscard]] Status set_shutdown(const bool released) noexcept
    {
        if (gpio_ == nullptr) {
            return Status::GpioError;
        }
        if (!xshut_configured_) {
            if (gpio_->configure(
                    xshut_pin_, platform::GpioDirection::Output) != platform::GpioStatus::Ok) {
                return Status::GpioError;
            }
            xshut_configured_ = true;
        }
        return gpio_->write(xshut_pin_, released) == platform::GpioStatus::Ok
            ? Status::Ok
            : Status::GpioError;
    }

    /** @brief Clear only software state; use after power-cycle/XSHUT reset. */
    void reset_state() noexcept
    {
        stop_variable_ = 0U;
        spad_count_ = 0U;
        spad_is_aperture_ = false;
        spad_map_.fill(0U);
        static_config_index_ = 0U;
        init_stage_ = InitStage::Identity;
        initialized_ = false;
    }

    [[nodiscard]] std::uint8_t address() const noexcept { return device_.address(); }
    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] std::uint8_t silicon_revision() const noexcept { return kSupportedRevision; }
    [[nodiscard]] std::uint32_t error_count() const noexcept { return device_.error_count(); }
    [[nodiscard]] bool has_xshut() const noexcept { return gpio_ != nullptr; }

    /**
     * @brief Execute one bounded initialization phase.
     * @return Busy means the caller should schedule another step; Ok means ready.
     *
     * Device identity is checked before any configuration writes. Only the
     * VL53L0X 1.0 silicon cut documented by the project datasheet reference
     * register values is accepted; unknown cuts fail closed.
     */
    [[nodiscard]] Status initialize_step() noexcept
    {
        if (initialized_) {
            return Status::Ok;
        }

        switch (init_stage_) {
        case InitStage::Identity:
            return identify_and_enter_data_init();
        case InitStage::DataInitExit:
            return finish_data_init();
        case InitStage::SpadSetup:
            return run_spad_setup();
        case InitStage::SpadPoll:
            return poll_spad_info();
        case InitStage::SpadRestore:
            return restore_spad_page();
        case InitStage::StaticConfig:
            return write_static_config();
        case InitStage::InterruptSetup:
            return setup_interrupt_output();
        case InitStage::VhvCalibrationStart:
            return start_vhv_calibration();
        case InitStage::VhvCalibrationPoll:
            return poll_vhv_calibration();
        case InitStage::PhaseCalibrationStart:
            return start_phase_calibration();
        case InitStage::PhaseCalibrationPoll:
            return poll_phase_calibration();
        case InitStage::Complete:
            initialized_ = true;
            return Status::Ok;
        case InitStage::Fault:
        default:
            return Status::InvalidData;
        }
    }

    /** @brief Begin a single-shot range measurement; no waiting/polling is done here. */
    [[nodiscard]] Status start_single_shot() noexcept
    {
        if (!initialized_) {
            return Status::NotInitialized;
        }

        // Re-establish the private stop-variable context before every single shot.
        constexpr RegisterValue setup[] = {
            {0x80U, 0x01U}, {0xFFU, 0x01U}, {0x00U, 0x00U},
            {0x91U, 0x00U}, // Replaced below with the value saved during DataInit.
            {0x00U, 0x01U}, {0xFFU, 0x00U}, {0x80U, 0x00U},
            {kSystemRangeStart, 0x01U}
        };
        for (std::size_t i = 0U; i < sizeof(setup) / sizeof(setup[0U]); ++i) {
            const std::uint8_t value = i == 3U ? stop_variable_ : setup[i].value;
            if (device_.write_reg(setup[i].reg, value) != platform::I2cStatus::Ok) {
                return Status::BusError;
            }
        }
        return Status::Ok;
    }

    /** @brief Poll the status register; Busy means the sensor has not raised data-ready. */
    [[nodiscard]] Status poll_measurement_ready(bool& ready) noexcept
    {
        ready = false;
        if (!initialized_) {
            return Status::NotInitialized;
        }
        std::uint8_t value = 0U;
        if (device_.read_reg(kResultInterruptStatus, value) != platform::I2cStatus::Ok) {
            return Status::BusError;
        }
        ready = (value & 0x07U) != 0U;
        return ready ? Status::Ok : Status::Busy;
    }

    /** @brief Read one complete result snapshot and clear the device interrupt latch. */
    [[nodiscard]] Status read_measurement(RangeReading& output) noexcept
    {
        output = RangeReading{};
        if (!initialized_) {
            return Status::NotInitialized;
        }

        std::uint8_t bytes[12U]{};
        if (device_.read_regs(kResultRangeStatus, bytes, sizeof(bytes)) !=
            platform::I2cStatus::Ok) {
            return Status::BusError;
        }

        output.device_status = static_cast<std::uint8_t>((bytes[0U] & 0x78U) >> 3U);
        output.range_status = normalize_range_status(output.device_status);
        output.effective_spad_count = read_be16(&bytes[2U]);
        output.signal_rate_q9_7 = read_be16(&bytes[6U]);
        output.ambient_rate_q9_7 = read_be16(&bytes[8U]);
        output.distance_mm = read_be16(&bytes[10U]);

        const std::uint32_t quality_numerator =
            static_cast<std::uint32_t>(output.signal_rate_q9_7) * 100U;
        const std::uint32_t quality = quality_numerator / 128U;
        output.quality = static_cast<std::uint8_t>(quality > 100U ? 100U : quality);

        const platform::I2cStatus clear_status =
            device_.write_reg(kSystemInterruptClear, 0x01U);
        if (clear_status != platform::I2cStatus::Ok) {
            output = RangeReading{};
            return Status::BusError;
        }

        if (output.range_status != 0U) {
            return Status::InvalidStatus;
        }
        if (output.distance_mm == 0U ||
            output.distance_mm == kNoTargetDistanceMm ||
            output.distance_mm == 0x1FFFU) {
            return Status::OutOfRange;
        }
        if (output.effective_spad_count == 0U ||
            output.signal_rate_q9_7 < kMinReturnSignalQ9_7 ||
            output.quality == 0U) {
            return Status::InvalidQuality;
        }

        output.valid = true;
        return Status::Ok;
    }

    /**
     * @brief Normalize ST device status to the API RangeStatus values.
     *
     * 0 means valid; 1..5 are Sigma, Signal, MinRange, Phase and Hardware
     * failures. 255 represents an unspecified/no-update internal status.
     */
    [[nodiscard]] static constexpr std::uint8_t normalize_range_status(
        const std::uint8_t device_status) noexcept
    {
        switch (device_status) {
        case 11U: return 0U; // Range Valid.
        case 4U: return 2U;  // Signal Fail.
        case 6U:
        case 9U: return 4U;  // Phase Fail.
        case 8U:
        case 10U: return 3U; // Min Range Fail.
        case 1U:
        case 2U:
        case 3U: return 5U;  // Hardware Fail.
        default: return 0xFFU;
        }
    }

    /** @brief Validate a result and build a fresh DistanceSensor message. */
    [[nodiscard]] static Status make_message(
        const std::uint8_t range_status,
        const std::uint16_t millimetres,
        const std::uint16_t min_mm,
        const std::uint16_t max_mm,
        const std::uint8_t quality,
        const std::uint64_t sample_time,
        const std::uint64_t now,
        const std::uint64_t max_age,
        msg::DistanceSensor& output) noexcept
    {
        output = msg::DistanceSensor{};
        output.range_status = range_status;
        output.signal_quality = quality;

        if (range_status != 0U) {
            return Status::InvalidStatus;
        }
        if (quality < kMinimumValidQuality || quality > 100U) {
            return Status::InvalidQuality;
        }
        if (min_mm == 0U || max_mm <= min_mm ||
            millimetres == 0U || millimetres == kNoTargetDistanceMm ||
            millimetres == 0x1FFFU ||
            millimetres < min_mm || millimetres > max_mm) {
            return Status::OutOfRange;
        }
        if (now < sample_time || now - sample_time > max_age) {
            return Status::Stale;
        }

        output.timestamp = now;
        output.timestamp_sample = sample_time;
        output.current_distance_m = static_cast<float>(millimetres) * 0.001F;
        output.min_distance_m = static_cast<float>(min_mm) * 0.001F;
        output.max_distance_m = static_cast<float>(max_mm) * 0.001F;
        output.valid = true;
        return Status::Ok;
    }

private:
    struct RegisterValue final {
        std::uint8_t reg;
        std::uint8_t value;
    };

    enum class InitStage : std::uint8_t {
        Identity,
        DataInitExit,
        SpadSetup,
        SpadPoll,
        SpadRestore,
        StaticConfig,
        InterruptSetup,
        VhvCalibrationStart,
        VhvCalibrationPoll,
        PhaseCalibrationStart,
        PhaseCalibrationPoll,
        Complete,
        Fault
    };

    [[nodiscard]] Status identify_and_enter_data_init() noexcept
    {
        std::uint8_t model = 0U;
        std::uint8_t module = 0U;
        std::uint8_t revision = 0U;
        if (device_.read_reg(kModelIdRegister, model) != platform::I2cStatus::Ok ||
            device_.read_reg(kModuleTypeRegister, module) != platform::I2cStatus::Ok ||
            device_.read_reg(kRevisionRegister, revision) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        if (model != kModelId || module != kModuleType) {
            init_stage_ = InitStage::Fault;
            return Status::WrongIdentity;
        }
        if (revision != kSupportedRevision) {
            init_stage_ = InitStage::Fault;
            return Status::UnsupportedRevision;
        }

        constexpr RegisterValue enter[] = {
            {0x88U, 0x00U}, {0x80U, 0x01U}, {0xFFU, 0x01U}, {0x00U, 0x00U}
        };
        for (const auto& reg : enter) {
            if (device_.write_reg(reg.reg, reg.value) != platform::I2cStatus::Ok) {
                init_stage_ = InitStage::Fault;
                return Status::BusError;
            }
        }
        if (device_.read_reg(0x91U, stop_variable_) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        constexpr RegisterValue leave[] = {
            {0x00U, 0x01U}, {0xFFU, 0x00U}, {0x80U, 0x00U}
        };
        for (const auto& reg : leave) {
            if (device_.write_reg(reg.reg, reg.value) != platform::I2cStatus::Ok) {
                init_stage_ = InitStage::Fault;
                return Status::BusError;
            }
        }

        std::uint8_t control = 0U;
        if (device_.read_reg(0x60U, control) != platform::I2cStatus::Ok ||
            device_.write_reg(0x60U, static_cast<std::uint8_t>(control | 0x12U)) !=
                platform::I2cStatus::Ok ||
            device_.write_reg(0x01U, 0xFFU) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }

        init_stage_ = InitStage::SpadSetup;
        return Status::Busy;
    }

    [[nodiscard]] Status finish_data_init() noexcept
    {
        init_stage_ = InitStage::SpadSetup;
        return Status::Busy;
    }

    [[nodiscard]] Status run_spad_setup() noexcept
    {
        constexpr RegisterValue setup[] = {
            {0x80U, 0x01U}, {0xFFU, 0x01U}, {0x00U, 0x00U},
            {0xFFU, 0x06U}
        };
        for (const auto& reg : setup) {
            if (device_.write_reg(reg.reg, reg.value) != platform::I2cStatus::Ok) {
                init_stage_ = InitStage::Fault;
                return Status::BusError;
            }
        }

        std::uint8_t value = 0U;
        if (device_.read_reg(0x83U, value) != platform::I2cStatus::Ok ||
            device_.write_reg(0x83U, static_cast<std::uint8_t>(value | 0x04U)) !=
                platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }

        // Dynamic reference-SPAD configuration from the ST/Adafruit
        // VL53L0X reference initialization flow.
        constexpr RegisterValue dynamic_spad_setup[] = {
            {0xFFU, 0x01U},
            {0x4FU, 0x00U}, // DYNAMIC_SPAD_REF_EN_START_OFFSET
            {0x4EU, 0x2CU}, // DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD
            {0xFFU, 0x00U},
            {0xB6U, 0xB4U}, // GLOBAL_CONFIG_REF_EN_START_SELECT
        };
        for (const auto& reg : dynamic_spad_setup) {
            if (device_.write_reg(reg.reg, reg.value) != platform::I2cStatus::Ok) {
                init_stage_ = InitStage::Fault;
                return Status::BusError;
            }
        }

        constexpr RegisterValue poll_setup[] = {
            {0xFFU, 0x07U}, {0x81U, 0x01U}, {0x80U, 0x01U},
            {0x94U, 0x6BU}, {0x83U, 0x00U}
        };
        for (const auto& reg : poll_setup) {
            if (device_.write_reg(reg.reg, reg.value) != platform::I2cStatus::Ok) {
                init_stage_ = InitStage::Fault;
                return Status::BusError;
            }
        }
        init_stage_ = InitStage::SpadPoll;
        return Status::Busy;
    }

    [[nodiscard]] Status poll_spad_info() noexcept
    {
        std::uint8_t ready = 0U;
        if (device_.read_reg(0x83U, ready) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        if (ready == 0U) {
            return Status::Busy;
        }

        std::uint8_t info = 0U;
        if (device_.write_reg(0x83U, 0x01U) != platform::I2cStatus::Ok ||
            device_.read_reg(0x92U, info) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }

        spad_count_ = static_cast<std::uint8_t>(info & 0x7FU);
        spad_is_aperture_ = (info & 0x80U) != 0U;
        if (spad_count_ == 0U || spad_count_ > 48U) {
            init_stage_ = InitStage::Fault;
            return Status::InvalidData;
        }

        if (device_.write_reg(0x81U, 0x00U) != platform::I2cStatus::Ok ||
            device_.write_reg(0xFFU, 0x06U) != platform::I2cStatus::Ok ||
            device_.read_reg(0x83U, ready) != platform::I2cStatus::Ok ||
            device_.write_reg(0x83U, static_cast<std::uint8_t>(ready & 0xFBU)) !=
                platform::I2cStatus::Ok ||
            device_.write_reg(0xFFU, 0x01U) != platform::I2cStatus::Ok ||
            device_.write_reg(0x00U, 0x01U) != platform::I2cStatus::Ok ||
            device_.write_reg(0xFFU, 0x00U) != platform::I2cStatus::Ok ||
            device_.write_reg(0x80U, 0x00U) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }

        if (device_.read_regs(0xB0U, spad_map_.data(), spad_map_.size()) !=
            platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }

        const std::uint8_t first_spad = spad_is_aperture_ ? 12U : 0U;
        std::uint8_t enabled = 0U;
        for (std::uint8_t i = 0U; i < 48U; ++i) {
            const std::size_t byte = static_cast<std::size_t>(i / 8U);
            const std::uint8_t mask = static_cast<std::uint8_t>(1U << (i % 8U));
            if (i < first_spad || enabled >= spad_count_) {
                spad_map_[byte] = static_cast<std::uint8_t>(spad_map_[byte] & ~mask);
            } else if ((spad_map_[byte] & mask) != 0U) {
                ++enabled;
            }
        }

        for (std::size_t i = 0U; i < spad_map_.size(); ++i) {
            if (device_.write_reg(
                    static_cast<std::uint8_t>(0xB0U + i), spad_map_[i]) !=
                platform::I2cStatus::Ok) {
                init_stage_ = InitStage::Fault;
                return Status::BusError;
            }
        }

        static_config_index_ = 0U;
        init_stage_ = InitStage::StaticConfig;
        return Status::Busy;
    }

    [[nodiscard]] Status restore_spad_page() noexcept
    {
        init_stage_ = InitStage::StaticConfig;
        return Status::Busy;
    }

    [[nodiscard]] Status write_static_config() noexcept
    {
        constexpr RegisterValue config[] = {
            {0xFFU,0x01U},{0x00U,0x00U},{0xFFU,0x00U},{0x09U,0x00U},
            {0x10U,0x00U},{0x11U,0x00U},{0x24U,0x01U},{0x25U,0xFFU},
            {0x75U,0x00U},{0xFFU,0x01U},{0x4EU,0x2CU},{0x48U,0x00U},
            {0x30U,0x20U},{0xFFU,0x00U},{0x30U,0x09U},{0x54U,0x00U},
            {0x31U,0x04U},{0x32U,0x03U},{0x40U,0x83U},{0x46U,0x25U},
            {0x60U,0x00U},{0x27U,0x00U},{0x50U,0x06U},{0x51U,0x00U},
            {0x52U,0x96U},{0x56U,0x08U},{0x57U,0x30U},{0x61U,0x00U},
            {0x62U,0x00U},{0x64U,0x00U},{0x65U,0x00U},{0x66U,0xA0U},
            {0xFFU,0x01U},{0x22U,0x32U},{0x47U,0x14U},{0x49U,0xFFU},
            {0x4AU,0x00U},{0xFFU,0x00U},{0x7AU,0x0AU},{0x7BU,0x00U},
            {0x78U,0x21U},{0xFFU,0x01U},{0x23U,0x34U},{0x42U,0x00U},
            {0x44U,0xFFU},{0x45U,0x26U},{0x46U,0x05U},{0x40U,0x40U},
            {0x0EU,0x06U},{0x20U,0x1AU},{0x43U,0x40U},{0xFFU,0x00U},
            {0x34U,0x03U},{0x35U,0x44U},{0xFFU,0x01U},{0x31U,0x04U},
            {0x4BU,0x09U},{0x4CU,0x05U},{0x4DU,0x04U},{0xFFU,0x00U},
            {0x44U,0x00U},{0x45U,0x20U},{0x47U,0x08U},{0x48U,0x28U},
            {0x67U,0x00U},{0x70U,0x04U},{0x71U,0x01U},{0x72U,0xFEU},
            {0x76U,0x00U},{0x77U,0x00U},{0xFFU,0x01U},{0x0DU,0x01U},
            {0xFFU,0x00U},{0x80U,0x01U},{0x01U,0xF8U},{0xFFU,0x01U},
            {0x8EU,0x01U},{0x00U,0x01U},{0xFFU,0x00U},{0x80U,0x00U}
        };
        constexpr std::size_t kBatchWrites = 4U;
        for (std::size_t i = 0U; i < kBatchWrites && static_config_index_ <
             sizeof(config) / sizeof(config[0U]); ++i, ++static_config_index_) {
            const auto& reg = config[static_config_index_];
            if (device_.write_reg(reg.reg, reg.value) != platform::I2cStatus::Ok) {
                init_stage_ = InitStage::Fault;
                return Status::BusError;
            }
        }
        if (static_config_index_ < sizeof(config) / sizeof(config[0U])) {
            return Status::Busy;
        }
        init_stage_ = InitStage::InterruptSetup;
        return Status::Busy;
    }

    [[nodiscard]] Status setup_interrupt_output() noexcept
    {
        std::uint8_t mux = 0U;
        if (device_.write_reg(0x0AU, 0x04U) != platform::I2cStatus::Ok ||
            device_.read_reg(0x84U, mux) != platform::I2cStatus::Ok ||
            device_.write_reg(0x84U, static_cast<std::uint8_t>(mux & 0xEFU)) !=
                platform::I2cStatus::Ok ||
            device_.write_reg(kSystemInterruptClear, 0x01U) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        init_stage_ = InitStage::VhvCalibrationStart;
        return Status::Busy;
    }

    [[nodiscard]] Status start_vhv_calibration() noexcept
    {
        if (device_.write_reg(0x01U, 0x01U) != platform::I2cStatus::Ok ||
            device_.write_reg(kSystemRangeStart, 0x41U) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        init_stage_ = InitStage::VhvCalibrationPoll;
        return Status::Busy;
    }

    [[nodiscard]] Status poll_vhv_calibration() noexcept
    {
        std::uint8_t interrupt = 0U;
        if (device_.read_reg(kResultInterruptStatus, interrupt) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        if ((interrupt & 0x07U) == 0U) {
            return Status::Busy;
        }
        if (device_.write_reg(kSystemInterruptClear, 0x01U) != platform::I2cStatus::Ok ||
            device_.write_reg(kSystemRangeStart, 0x00U) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        init_stage_ = InitStage::PhaseCalibrationStart;
        return Status::Busy;
    }

    [[nodiscard]] Status start_phase_calibration() noexcept
    {
        if (device_.write_reg(0x01U, 0x02U) != platform::I2cStatus::Ok ||
            device_.write_reg(kSystemRangeStart, 0x01U) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        init_stage_ = InitStage::PhaseCalibrationPoll;
        return Status::Busy;
    }

    [[nodiscard]] Status poll_phase_calibration() noexcept
    {
        std::uint8_t interrupt = 0U;
        if (device_.read_reg(kResultInterruptStatus, interrupt) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        if ((interrupt & 0x07U) == 0U) {
            return Status::Busy;
        }
        if (device_.write_reg(kSystemInterruptClear, 0x01U) != platform::I2cStatus::Ok ||
            device_.write_reg(kSystemRangeStart, 0x00U) != platform::I2cStatus::Ok ||
            device_.write_reg(0x01U, 0xE8U) != platform::I2cStatus::Ok) {
            init_stage_ = InitStage::Fault;
            return Status::BusError;
        }
        init_stage_ = InitStage::Complete;
        return Status::Busy;
    }

    [[nodiscard]] static constexpr std::uint16_t read_be16(const std::uint8_t* bytes) noexcept
    {
        return static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(bytes[0U]) << 8U) |
            static_cast<std::uint16_t>(bytes[1U]));
    }

    drivers::I2CDevice device_;
    platform::Gpio* gpio_{nullptr};
    std::uint8_t xshut_pin_{13U};
    std::uint8_t stop_variable_{0U};
    std::uint8_t spad_count_{0U};
    bool spad_is_aperture_{false};
    bool xshut_configured_{false};
    bool initialized_{false};
    std::array<std::uint8_t, 6U> spad_map_{};
    std::size_t static_config_index_{0U};
    InitStage init_stage_{InitStage::Identity};
};

} // namespace shahbaz::drivers::vl53l0x
