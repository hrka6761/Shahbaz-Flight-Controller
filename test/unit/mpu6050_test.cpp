#include <array>
#include <cstdint>
#include <gtest/gtest.h>
#include "fake_platform.hpp"
#include "shahbaz/drivers/mpu6050/MPU6050.hpp"

namespace {
class MpuBus final : public shahbaz::platform::I2cBus {
public:
    shahbaz::platform::I2cStatus write(std::uint8_t,const std::uint8_t*,std::size_t,std::uint32_t)noexcept override{return next;}
    shahbaz::platform::I2cStatus read(std::uint8_t,std::uint8_t*,std::size_t,std::uint32_t)noexcept override{return next;}
    shahbaz::platform::I2cStatus write_read(std::uint8_t,const std::uint8_t* tx_dummy,std::size_t,std::uint8_t* out,std::size_t n,std::uint32_t)noexcept override
    { const auto reg=*tx_dummy; if(next!=shahbaz::platform::I2cStatus::Ok){auto s=next;next=shahbaz::platform::I2cStatus::Ok;return s;} if(reg==0x75U){out[0]=identity;return shahbaz::platform::I2cStatus::Ok;} if(reg==0x3BU&&n==14U){for(std::size_t i=0;i<n;++i)out[i]=sample[i];return shahbaz::platform::I2cStatus::Ok;}return shahbaz::platform::I2cStatus::Ok; }
    shahbaz::platform::I2cStatus next{shahbaz::platform::I2cStatus::Ok};std::uint8_t identity{0x68U};std::array<std::uint8_t,14> sample{};
};
void set_word(std::array<std::uint8_t,14>& b,std::size_t i,std::int16_t v){const auto u=static_cast<std::uint16_t>(v);b[i]=static_cast<std::uint8_t>(u>>8U);b[i+1]=static_cast<std::uint8_t>(u);}
}
TEST(MPU6050, InitializesParsesBurstAndLatchesDrdy)
{
    MpuBus bus;shahbaz::test::FakeGpio gpio;shahbaz::drivers::mpu6050::MPU6050 imu{bus,&gpio};ASSERT_EQ(imu.init(),shahbaz::drivers::mpu6050::Status::Ok);
    set_word(bus.sample,4,4096);set_word(bus.sample,8,164);shahbaz::msg::SensorAccel a{};shahbaz::msg::SensorGyro g{};
    ASSERT_EQ(imu.read_sample(a,g,1234U),shahbaz::drivers::mpu6050::Status::Ok);EXPECT_NEAR(a.xyz_m_s2[2],9.80665F,0.001F);EXPECT_NEAR(g.xyz_rad_s[0],0.1745329F,0.0001F);EXPECT_EQ(a.timestamp_sample,1234U);
    ASSERT_EQ(gpio.trigger_isr(12U),shahbaz::platform::GpioStatus::Ok);EXPECT_TRUE(imu.data_ready());
}
TEST(MPU6050, RejectsIdentityAndDoesNotMarkFailedReadValid)
{
    MpuBus bus;bus.identity=0x70U;shahbaz::drivers::mpu6050::MPU6050 bad{bus};EXPECT_EQ(bad.init(),shahbaz::drivers::mpu6050::Status::WrongIdentity);
    bus.identity=0x68U;shahbaz::drivers::mpu6050::MPU6050 imu{bus};ASSERT_EQ(imu.init(),shahbaz::drivers::mpu6050::Status::Ok);bus.next=shahbaz::platform::I2cStatus::Nack;
    shahbaz::msg::SensorAccel a{};shahbaz::msg::SensorGyro g{};EXPECT_EQ(imu.read_sample(a,g),shahbaz::drivers::mpu6050::Status::BusError);EXPECT_FALSE(a.valid);EXPECT_FALSE(g.valid);EXPECT_EQ(imu.error_count(),1U);
}
