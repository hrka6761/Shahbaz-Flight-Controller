/** @file MS5611.hpp @brief Nonblocking MS5611 conversion stages and datasheet compensation. */
#pragma once
#include <array>
#include <cstdint>
#include "shahbaz/drivers/I2CDevice.hpp"
#include "shahbaz/platform/hrt.hpp"
namespace shahbaz::drivers::ms5611 {
enum class Status:std::uint8_t{Ok,BusError,BadCrc,InvalidData,Busy};
struct Reading final{float pressure_pa{0},temperature_c{0};bool valid{false};};
class MS5611 final{
public:
 explicit MS5611(platform::I2cBus& bus,std::uint8_t address=0x77U)noexcept:device_(bus,address){}
 [[nodiscard]] Status probe()noexcept{std::uint8_t cmd=0x1EU;if(device_.write_command(cmd)!=platform::I2cStatus::Ok)return Status::BusError;for(unsigned i=0;i<8;++i){std::uint8_t b[2]{};if(device_.read_regs(static_cast<std::uint8_t>(0xA0U+2U*i),b,2)!=platform::I2cStatus::Ok)return Status::BusError;prom_[i]=static_cast<std::uint16_t>((b[0]<<8U)|b[1]);}return crc4(prom_)==((prom_[0]>>12U)&0xFU)?Status::Ok:Status::BadCrc;}
 [[nodiscard]] static std::uint8_t crc4(std::array<std::uint16_t,8> p)noexcept{p[0]&=0x0FFFU;p[7]=0;std::uint16_t rem=0;for(unsigned i=0;i<16;++i){rem^=(i&1U)?static_cast<std::uint16_t>(p[i>>1U]&0x00FFU):static_cast<std::uint16_t>(p[i>>1U]>>8U);for(unsigned b=0;b<8;++b)rem=(rem&0x8000U)?static_cast<std::uint16_t>((rem<<1U)^0x3000U):static_cast<std::uint16_t>(rem<<1U);}return static_cast<std::uint8_t>((rem>>12U)&0xFU);}
 [[nodiscard]] Status start_temperature()noexcept{return start(0x54U);}
 [[nodiscard]] Status start_pressure()noexcept{return start(0x44U);}
 [[nodiscard]] Status read_adc(std::uint32_t& value)noexcept{std::uint8_t cmd=0;std::uint8_t b[3]{};if(device_.read_regs(cmd,b,3)!=platform::I2cStatus::Ok)return Status::BusError;value=(static_cast<std::uint32_t>(b[0])<<16U)|(static_cast<std::uint32_t>(b[1])<<8U)|b[2];return value==0U?Status::InvalidData:Status::Ok;}
 void set_d2(std::uint32_t v)noexcept{d2_=v;}
 [[nodiscard]] Status calculate(std::uint32_t d1,Reading& out)const noexcept{return calculate_compensation(prom_,d1,d2_,out);}
 [[nodiscard]] static Status calculate_compensation(const std::array<std::uint16_t,8>& p,std::uint32_t d1,std::uint32_t d2,Reading& out)noexcept{if(d1==0||d2==0)return Status::InvalidData;const std::int64_t dt=static_cast<std::int64_t>(d2)-(static_cast<std::int64_t>(p[5])<<8U);std::int64_t temp=2000+(dt*p[6])/8388608LL;std::int64_t off=(static_cast<std::int64_t>(p[2])<<16U)+(static_cast<std::int64_t>(p[4])*dt)/128LL;std::int64_t sens=(static_cast<std::int64_t>(p[1])<<15U)+(static_cast<std::int64_t>(p[3])*dt)/256LL;std::int64_t t2=0,off2=0,sens2=0;if(temp<2000){const auto delta=temp-2000;t2=(dt*dt)>>31U;off2=(5*delta*delta)>>1U;sens2=(5*delta*delta)>>2U;if(temp< -1500){const auto cold=temp+1500;off2+=7*cold*cold;sens2+=(11*cold*cold)>>1U;}}temp-=t2;off-=off2;sens-=sens2;const std::int64_t centi_mbar=((static_cast<std::int64_t>(d1)*sens>>21U)-off)>>15U;if(centi_mbar<1000||centi_mbar>120000)return Status::InvalidData;out.pressure_pa=static_cast<float>(centi_mbar);out.temperature_c=static_cast<float>(temp)*0.01F;out.valid=true;return Status::Ok;}
 [[nodiscard]] std::uint32_t error_count()const noexcept{return device_.error_count();}
private:Status start(std::uint8_t cmd)noexcept{return device_.write_reg(cmd,0)==platform::I2cStatus::Ok?Status::Ok:Status::BusError;}I2CDevice device_;std::array<std::uint16_t,8>prom_{};std::uint32_t d2_{0};
};
} // namespace shahbaz::drivers::ms5611
