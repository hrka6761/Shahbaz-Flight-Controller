/** @file MPU6050.hpp @brief Host-testable MPU6050 initialization, burst read and DRDY latch. */
#pragma once
#include <atomic>
#include <cstdint>
#include "shahbaz/drivers/I2CDevice.hpp"
#include "shahbaz/drivers/mpu6050/MPU6050_registers.hpp"
#include "shahbaz/platform/gpio.hpp"
#include "shahbaz/platform/hrt.hpp"
#include "messages.hpp"
namespace shahbaz::drivers::mpu6050 {
enum class Status : std::uint8_t { Ok, NotInitialized, WrongIdentity, BusError, InvalidSample };
class MPU6050 final {
public:
    MPU6050(platform::I2cBus& bus,platform::Gpio* gpio=nullptr,std::uint8_t interrupt_pin=12U,std::uint8_t address=0x68U) noexcept
        :device_(bus,address),gpio_(gpio),interrupt_pin_(interrupt_pin){}
    [[nodiscard]] Status init() noexcept
    {
        std::uint8_t id=0;if(device_.read_reg(reg::kWhoAmI,id)!=platform::I2cStatus::Ok)return Status::BusError;if((id&0x7EU)!=reg::kExpectedWhoAmI)return Status::WrongIdentity;
        if(device_.write_reg(reg::kPwrMgmt1,0x01U)!=platform::I2cStatus::Ok||device_.write_reg(reg::kSmplrtDiv,0x04U)!=platform::I2cStatus::Ok||device_.write_reg(reg::kConfig,0x03U)!=platform::I2cStatus::Ok||device_.write_reg(reg::kGyroConfig,reg::kGyro2000Dps)!=platform::I2cStatus::Ok||device_.write_reg(reg::kAccelConfig,reg::kAccel8G)!=platform::I2cStatus::Ok||device_.write_reg(reg::kIntPinCfg,0x00U)!=platform::I2cStatus::Ok)return Status::BusError;
        if(gpio_!=nullptr){if(gpio_->configure(interrupt_pin_,platform::GpioDirection::Input)!=platform::GpioStatus::Ok||gpio_->register_isr(interrupt_pin_,platform::GpioEdge::Rising,&on_drdy,this)!=platform::GpioStatus::Ok)return Status::BusError;}
        if(device_.write_reg(reg::kIntEnable,reg::kDataReadyEnable)!=platform::I2cStatus::Ok)return Status::BusError;
        initialized_=true;return Status::Ok;
    }
    [[nodiscard]] Status read_sample(msg::SensorAccel& accel,msg::SensorGyro& gyro,std::uint64_t sample_time_us=platform::hrt_absolute_time()) noexcept
    {
        if(!initialized_)return Status::NotInitialized;
        std::uint8_t bytes[14]{};
        if(device_.read_regs(reg::kAccelXoutH,bytes,sizeof(bytes))!=platform::I2cStatus::Ok)return Status::BusError;
        const std::int16_t ax=word(bytes[0],bytes[1]),ay=word(bytes[2],bytes[3]),az=word(bytes[4],bytes[5]);const std::int16_t gx=word(bytes[8],bytes[9]),gy=word(bytes[10],bytes[11]),gz=word(bytes[12],bytes[13]);
        accel.timestamp=sample_time_us;accel.timestamp_sample=sample_time_us;accel.xyz_m_s2[0]=ax*reg::kGravity/reg::kAccelLsbPerG;accel.xyz_m_s2[1]=ay*reg::kGravity/reg::kAccelLsbPerG;accel.xyz_m_s2[2]=az*reg::kGravity/reg::kAccelLsbPerG;accel.valid=true;
        gyro.timestamp=sample_time_us;gyro.timestamp_sample=sample_time_us;gyro.xyz_rad_s[0]=gx/reg::kGyroLsbPerDps*reg::kDegToRad;gyro.xyz_rad_s[1]=gy/reg::kGyroLsbPerDps*reg::kDegToRad;gyro.xyz_rad_s[2]=gz/reg::kGyroLsbPerDps*reg::kDegToRad;gyro.valid=true;drdy_pending_.store(false,std::memory_order_release);return Status::Ok;
    }
    [[nodiscard]] bool data_ready() const noexcept{return drdy_pending_.load(std::memory_order_acquire);}
    [[nodiscard]] std::uint32_t error_count() const noexcept{return device_.error_count();}
private:
    static std::int16_t word(std::uint8_t hi,std::uint8_t lo) noexcept{return static_cast<std::int16_t>((static_cast<std::uint16_t>(hi)<<8U)|lo);}
    static void on_drdy(void* context){static_cast<MPU6050*>(context)->drdy_pending_.store(true,std::memory_order_release);}
    I2CDevice device_;platform::Gpio* gpio_;std::uint8_t interrupt_pin_;bool initialized_{false};std::atomic<bool> drdy_pending_{false};
};
} // namespace shahbaz::drivers::mpu6050
