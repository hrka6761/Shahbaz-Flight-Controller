#include <array>
#include <gtest/gtest.h>
#include "shahbaz/drivers/pwm_out/PwmOut.hpp"
namespace {class Pwm final:public shahbaz::platform::PwmTimer{public:shahbaz::platform::PwmStatus configure_channel(std::uint8_t c,std::uint32_t,std::uint16_t,std::uint16_t)noexcept override{channels[n++]=c;return shahbaz::platform::PwmStatus::Ok;}shahbaz::platform::PwmStatus set_pulse_width(std::uint8_t c,std::uint16_t p)noexcept override{++writes;if(c==fail_pin)return shahbaz::platform::PwmStatus::HardwareError;last[c]=p;return shahbaz::platform::PwmStatus::Ok;}shahbaz::platform::PwmStatus disable_channel(std::uint8_t)noexcept override{return shahbaz::platform::PwmStatus::Ok;}std::array<std::uint8_t,4>channels{};std::array<std::uint16_t,256>last{};std::size_t n{0};std::size_t writes{0};std::uint8_t fail_pin{255U};};}
TEST(PwmOut, MapsFourChannelsAndRequiresArmFreshValidCommand){Pwm pwm;shahbaz::drivers::pwm_out::PwmOut out{pwm,{400,900,1100,2000,900,100000}};ASSERT_EQ(out.init(),shahbaz::drivers::pwm_out::Status::Ok);EXPECT_EQ(pwm.channels[0],4);EXPECT_EQ(pwm.channels[3],7);shahbaz::msg::ActuatorMotors m{};shahbaz::msg::ActuatorArmed a{};EXPECT_EQ(out.update(m,a,10),shahbaz::drivers::pwm_out::Status::Disarmed);a.valid=true;a.armed=true;m.valid=true;m.valid_mask=0x0F;m.timestamp_sample=100;for(float& v:m.control)v=0.5F;EXPECT_EQ(out.update(m,a,101),shahbaz::drivers::pwm_out::Status::Ok);EXPECT_EQ(pwm.last[4],1550);}
TEST(PwmOut, RejectsStaleAndNanAndUsesExplicitDisarmedPulse){Pwm pwm;shahbaz::drivers::pwm_out::PwmOut out{pwm,{400,900,1100,2000,900,20}};ASSERT_EQ(out.init(),shahbaz::drivers::pwm_out::Status::Ok);shahbaz::msg::ActuatorMotors m{};shahbaz::msg::ActuatorArmed a{};a.valid=true;a.armed=true;m.valid=true;m.valid_mask=15;m.timestamp_sample=1;for(float& v:m.control)v=0.2F;EXPECT_EQ(out.update(m,a,30),shahbaz::drivers::pwm_out::Status::Stale);EXPECT_EQ(pwm.last[4],900);m.timestamp_sample=30;m.control[2]=NAN;EXPECT_EQ(out.update(m,a,30),shahbaz::drivers::pwm_out::Status::InvalidCommand);EXPECT_EQ(pwm.last[4],900);}
TEST(PwmOut, ReportsDisarmHardwareFailureAndAttemptsEveryChannel)
{
    Pwm pwm;
    shahbaz::drivers::pwm_out::PwmOut output{pwm, {400, 900, 1100, 2000, 900, 20}};
    ASSERT_EQ(output.init(), shahbaz::drivers::pwm_out::Status::Ok);
    pwm.fail_pin = 4U;
    shahbaz::msg::ActuatorMotors motors{};
    shahbaz::msg::ActuatorArmed armed{};
    EXPECT_EQ(output.update(motors, armed, 10U), shahbaz::drivers::pwm_out::Status::HardwareError);
    EXPECT_EQ(pwm.writes, 8U);
    EXPECT_EQ(pwm.last[5U], 900U);
    EXPECT_EQ(pwm.last[6U], 900U);
    EXPECT_EQ(pwm.last[7U], 900U);
}
