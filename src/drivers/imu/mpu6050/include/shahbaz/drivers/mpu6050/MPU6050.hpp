/**
 * @file MPU6050.hpp
 * @brief Host-testable MPU6050 register driver and data-ready interrupt adapter.
 */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "messages.hpp"
#include "shahbaz/drivers/I2CDevice.hpp"
#include "shahbaz/drivers/SensorHelpers.hpp"
#include "shahbaz/drivers/mpu6050/MPU6050_registers.hpp"
#include "shahbaz/middleware/work_queue/WorkQueue.hpp"
#include "shahbaz/platform/gpio.hpp"
#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::drivers::mpu6050 {

enum class Status : std::uint8_t {
    Ok,
    NotInitialized,
    WrongIdentity,
    BusError,
    GpioError,
    InvalidSample
};

/**
 * @brief MPU6050 configured for a 1 kHz sensor output data rate.
 *
 * The data-ready ISR only latches the event and requests scheduling through
 * WorkItem::ScheduleNowFromIsr(). I2C transactions and callbacks run in task
 * context. Axis rotation and bias calibration are owned by sensor_calibration.
 */
class MPU6050 final {
public:
    static constexpr std::uint8_t kDefaultAddress = 0x68U;
    static constexpr std::uint8_t kSampleRateDivider1Khz = 0U;

    explicit MPU6050(
        platform::I2cBus& bus,
        platform::Gpio* gpio = nullptr,
        const std::uint8_t interrupt_pin = 12U,
        const std::uint8_t address = kDefaultAddress,
        platform::IsrCriticalSection* const isr_critical_section = nullptr) noexcept
        : device_(bus, address),
          gpio_(gpio),
          interrupt_pin_(interrupt_pin),
          isr_critical_section_(isr_critical_section)
    {
    }

    MPU6050(const MPU6050&) = delete;
    MPU6050& operator=(const MPU6050&) = delete;

    ~MPU6050()
    {
        (void)deinit();
    }

    /**
     * @brief Probe and configure the device; repeated successful calls are harmless.
     * @return Ok only after the device and optional GPIO interrupt are configured.
     */
    [[nodiscard]] Status init() noexcept
    {
        if (initialized_) {
            return Status::Ok;
        }

        std::uint8_t identity = 0U;
        if (device_.read_reg(reg::kWhoAmI, identity) != platform::I2cStatus::Ok) {
            return Status::BusError;
        }
        if ((identity & 0x7EU) != reg::kExpectedWhoAmI) {
            record_driver_error();
            return Status::WrongIdentity;
        }

        if (device_.write_reg(reg::kPwrMgmt1, 0x01U) != platform::I2cStatus::Ok ||
            device_.write_reg(reg::kSmplrtDiv, kSampleRateDivider1Khz) != platform::I2cStatus::Ok ||
            device_.write_reg(reg::kConfig, reg::kDlpf3) != platform::I2cStatus::Ok ||
            device_.write_reg(reg::kGyroConfig, reg::kGyro2000Dps) != platform::I2cStatus::Ok ||
            device_.write_reg(reg::kAccelConfig, reg::kAccel8G) != platform::I2cStatus::Ok ||
            device_.write_reg(reg::kIntPinCfg, 0x00U) != platform::I2cStatus::Ok) {
            return Status::BusError;
        }

        if (gpio_ != nullptr && isr_critical_section_ != nullptr) {
            if (gpio_->configure(interrupt_pin_, platform::GpioDirection::Input) !=
                platform::GpioStatus::Ok) {
                return Status::GpioError;
            }
            if (gpio_->register_isr(
                    interrupt_pin_, platform::GpioEdge::Rising, &on_data_ready, this) !=
                platform::GpioStatus::Ok) {
                return Status::GpioError;
            }
            isr_registered_ = true;

            if (device_.write_reg(reg::kIntEnable, reg::kDataReadyEnable) !=
                platform::I2cStatus::Ok) {
                rollback_isr_registration();
                return Status::BusError;
            }
            interrupt_enabled_ = true;
        }

        initialized_ = true;
        return Status::Ok;
    }

    /**
     * @brief Disable data-ready and unregister the GPIO ISR.
     *
     * Call from task context after the worker has been stopped. The GPIO
     * backend and I2C bus must outlive this driver.
     */
    [[nodiscard]] Status deinit() noexcept
    {
        set_data_ready_work_item(nullptr);
        Status result = Status::Ok;

        if (interrupt_enabled_) {
            if (device_.write_reg(reg::kIntEnable, 0x00U) != platform::I2cStatus::Ok) {
                result = Status::BusError;
            } else {
                interrupt_enabled_ = false;
            }
        }

        if (isr_registered_ && gpio_ != nullptr) {
            if (gpio_->unregister_isr(interrupt_pin_) != platform::GpioStatus::Ok) {
                result = Status::GpioError;
            } else {
                isr_registered_ = false;
            }
        }

        clear_data_ready_flag();
        initialized_ = false;
        return result;
    }

    /** @brief Bind the work item under the same port critical section used by the DRDY ISR. */
    void set_data_ready_work_item(
        middleware::work_queue::WorkItem* const work_item) noexcept
    {
        if (isr_critical_section_ != nullptr) {
            platform::IsrCriticalGuard guard(*isr_critical_section_);
            data_ready_work_item_ = work_item;
        } else {
            // No GPIO ISR is registered without a critical-section provider.
            data_ready_work_item_ = work_item;
        }
    }

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }

    /**
     * @brief Read one coherent 14-byte accel/temperature/gyro sample.
     * @param accel Output accelerometer message, left invalid on failure.
     * @param gyro Output gyroscope message, left invalid on failure.
     * @param temperature_c Chip temperature in degrees Celsius.
     * @param sample_time_us Monotonic time associated with this read.
     */
    [[nodiscard]] Status read_sample(
        msg::SensorAccel& accel,
        msg::SensorGyro& gyro,
        float& temperature_c,
        const std::uint64_t sample_time_us = platform::hrt_absolute_time()) noexcept
    {
        accel = msg::SensorAccel{};
        gyro = msg::SensorGyro{};
        temperature_c = std::numeric_limits<float>::quiet_NaN();

        if (!initialized_) {
            return Status::NotInitialized;
        }

        // Consume the event being serviced. An interrupt arriving during the
        // I2C transaction sets the flag again and is therefore not lost.
        const bool servicing_data_ready = take_data_ready_flag();

        std::uint8_t bytes[14U]{};
        if (device_.read_regs(reg::kAccelXoutH, bytes, sizeof(bytes)) !=
            platform::I2cStatus::Ok) {
            if (servicing_data_ready) {
                restore_data_ready_flag();
            }
            return Status::BusError;
        }

        const std::array<std::int16_t, 3U> accel_raw{{
            word(bytes[0U], bytes[1U]),
            word(bytes[2U], bytes[3U]),
            word(bytes[4U], bytes[5U])
        }};
        const std::array<std::int16_t, 3U> gyro_raw{{
            word(bytes[8U], bytes[9U]),
            word(bytes[10U], bytes[11U]),
            word(bytes[12U], bytes[13U])
        }};

        const ::shahbaz::drivers::AccelHelper accel_helper{
            reg::kGravity / reg::kAccelLsbPerG};
        const ::shahbaz::drivers::GyroHelper gyro_helper{
            reg::kDegToRad / reg::kGyroLsbPerDps};

        if (!accel_helper.publish(
                accel_raw.data(), sample_time_us, sample_time_us, accel) ||
            !gyro_helper.publish(
                gyro_raw.data(), sample_time_us, sample_time_us, gyro)) {
            accel = msg::SensorAccel{};
            gyro = msg::SensorGyro{};
            if (servicing_data_ready) {
                restore_data_ready_flag();
            }
            return Status::InvalidSample;
        }

        const std::int16_t raw_temperature = word(bytes[6U], bytes[7U]);
        temperature_c = static_cast<float>(raw_temperature) / reg::kTemperatureLsbPerC +
                        reg::kTemperatureOffsetC;
        if (!std::isfinite(temperature_c)) {
            accel = msg::SensorAccel{};
            gyro = msg::SensorGyro{};
            temperature_c = std::numeric_limits<float>::quiet_NaN();
            return Status::InvalidSample;
        }

        return Status::Ok;
    }

    /** @brief Compatibility overload when the caller does not need chip temperature. */
    [[nodiscard]] Status read_sample(
        msg::SensorAccel& accel,
        msg::SensorGyro& gyro,
        const std::uint64_t sample_time_us = platform::hrt_absolute_time()) noexcept
    {
        float ignored_temperature_c = 0.0F;
        return read_sample(accel, gyro, ignored_temperature_c, sample_time_us);
    }

    [[nodiscard]] bool data_ready() const noexcept
    {
        if (isr_critical_section_ != nullptr) {
            platform::IsrCriticalGuard guard(*isr_critical_section_);
            return drdy_pending_;
        }
        return drdy_pending_;
    }

    [[nodiscard]] std::uint32_t error_count() const noexcept
    {
        const std::uint32_t bus_errors = device_.error_count();
        const std::uint32_t driver_errors = driver_errors_;
        const std::uint32_t maximum = std::numeric_limits<std::uint32_t>::max();
        return driver_errors > maximum - bus_errors ? maximum : bus_errors + driver_errors;
    }

private:
    void record_driver_error() noexcept
    {
        if (driver_errors_ != std::numeric_limits<std::uint32_t>::max()) {
            ++driver_errors_;
        }
    }

    [[nodiscard]] static std::int16_t word(
        const std::uint8_t high, const std::uint8_t low) noexcept
    {
        const std::uint16_t bits =
            static_cast<std::uint16_t>(
                (static_cast<std::uint16_t>(high) << 8U) |
                static_cast<std::uint16_t>(low));
        const std::int32_t signed_value = bits <= 0x7FFFU
            ? static_cast<std::int32_t>(bits)
            : static_cast<std::int32_t>(bits) - 0x10000;
        return static_cast<std::int16_t>(signed_value);
    }

    static void on_data_ready(void* const context) noexcept
    {
        auto* const self = static_cast<MPU6050*>(context);
        if (self == nullptr) {
            return;
        }
        if (self->isr_critical_section_ == nullptr) {
            return;
        }
        self->isr_critical_section_->enter_from_isr();
        self->drdy_pending_ = true;
        auto* const work_item = self->data_ready_work_item_;
        self->isr_critical_section_->exit_from_isr();
        if (work_item != nullptr) {
            (void)work_item->ScheduleNowFromIsr();
        }
    }

    void rollback_isr_registration() noexcept
    {
        set_data_ready_work_item(nullptr);
        if (isr_registered_ && gpio_ != nullptr) {
            if (gpio_->unregister_isr(interrupt_pin_) == platform::GpioStatus::Ok) {
                isr_registered_ = false;
            }
        }
        clear_data_ready_flag();
    }

    [[nodiscard]] bool take_data_ready_flag() noexcept
    {
        if (isr_critical_section_ != nullptr) {
            platform::IsrCriticalGuard guard(*isr_critical_section_);
            const bool pending = drdy_pending_;
            drdy_pending_ = false;
            return pending;
        }
        const bool pending = drdy_pending_;
        drdy_pending_ = false;
        return pending;
    }

    void restore_data_ready_flag() noexcept
    {
        if (isr_critical_section_ != nullptr) {
            platform::IsrCriticalGuard guard(*isr_critical_section_);
            drdy_pending_ = true;
        } else {
            drdy_pending_ = true;
        }
    }

    void clear_data_ready_flag() noexcept
    {
        if (isr_critical_section_ != nullptr) {
            platform::IsrCriticalGuard guard(*isr_critical_section_);
            drdy_pending_ = false;
        } else {
            drdy_pending_ = false;
        }
    }

    I2CDevice device_;
    platform::Gpio* gpio_{nullptr};
    std::uint8_t interrupt_pin_{12U};
    platform::IsrCriticalSection* isr_critical_section_{nullptr};
    middleware::work_queue::WorkItem* data_ready_work_item_{nullptr};
    bool initialized_{false};
    bool interrupt_enabled_{false};
    bool isr_registered_{false};
    bool drdy_pending_{false};
    std::uint32_t driver_errors_{0U};
};

} // namespace shahbaz::drivers::mpu6050
