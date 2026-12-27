/** @file SHT30.hpp @brief Nonblocking SHT30 single-shot command and CRC-checked decode. */
#pragma once
#include <array>
#include <cstdint>
#include "messages.hpp"
#include "shahbaz/platform/i2c_bus.hpp"
#include "shahbaz/system/Crc.hpp"
namespace shahbaz::drivers::sht30 {
enum class Status:std::uint8_t{Ok,BusError,CrcError,InvalidArgument};
class SHT30 final{
public:
 explicit SHT30(platform::I2cBus& bus,std::uint8_t address=0x44U,std::uint32_t timeout_us=10000U)noexcept:bus_(bus),address_(address),timeout_(timeout_us){}
 [[nodiscard]] Status start_measurement()noexcept{const std::uint8_t cmd[2]{0x24U,0x00U};if(bus_.write(address_,cmd,2U,timeout_)!=platform::I2cStatus::Ok){++errors_;return Status::BusError;}return Status::Ok;}
 [[nodiscard]] Status read(msg::SensorHygrometer& out,std::uint64_t time_us)noexcept{std::uint8_t b[6]{};if(bus_.read(address_,b,6U,timeout_)!=platform::I2cStatus::Ok){++errors_;out=msg::SensorHygrometer{};return Status::BusError;}const Status status=decode(b,time_us,out);if(status!=Status::Ok)++errors_;return status;}
 [[nodiscard]] static Status decode(const std::uint8_t* b,std::uint64_t time,msg::SensorHygrometer& out)noexcept{out=msg::SensorHygrometer{};if(b==nullptr)return Status::InvalidArgument;if(system::crc8_sht30(b,2U)!=b[2]||system::crc8_sht30(b+3,2U)!=b[5])return Status::CrcError;const std::uint16_t tr=static_cast<std::uint16_t>((b[0]<<8U)|b[1]);const std::uint16_t hr=static_cast<std::uint16_t>((b[3]<<8U)|b[4]);out.timestamp=time;out.timestamp_sample=time;out.temperature_c=-45.0F+175.0F*tr/65535.0F;out.humidity_rh=100.0F*hr/65535.0F;out.valid=true;return Status::Ok;}
 [[nodiscard]] std::uint32_t error_count()const noexcept{return errors_;}
private:platform::I2cBus& bus_;std::uint8_t address_;std::uint32_t timeout_,errors_{0};
};
} // namespace shahbaz::drivers::sht30
