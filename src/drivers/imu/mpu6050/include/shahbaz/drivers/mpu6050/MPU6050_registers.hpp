/** @file MPU6050_registers.hpp @brief MPU6050 register and scale constants. */
#pragma once
#include <cstdint>
namespace shahbaz::drivers::mpu6050::reg {
inline constexpr std::uint8_t kWhoAmI=0x75,kPwrMgmt1=0x6B,kSmplrtDiv=0x19,kConfig=0x1A,kGyroConfig=0x1B,kAccelConfig=0x1C,kIntPinCfg=0x37,kIntEnable=0x38,kAccelXoutH=0x3B;
inline constexpr std::uint8_t kExpectedWhoAmI=0x68,kDlpf3=0x03,kGyro2000Dps=0x18,kAccel8G=0x10,kDataReadyEnable=0x01;
inline constexpr float kAccelLsbPerG=4096.0F,kGyroLsbPerDps=16.4F,kGravity=9.80665F,kDegToRad=0.017453292519943295F;
inline constexpr float kTemperatureLsbPerC=340.0F,kTemperatureOffsetC=36.53F;
}
