#include <gtest/gtest.h>
#include "shahbaz/modules/ekf/EkfCore.hpp"
TEST(EkfCore, PropagatesNormalizedAttitudeAndKeepsCovariancePositive){shahbaz::modules::ekf::EkfCore ekf;for(int i=0;i<100000;++i)ASSERT_TRUE(ekf.predict({0,0,0},{0,0,-9.80665F},0.001F));const auto& s=ekf.state();EXPECT_NEAR(s.q[0],1.0F,1e-5F);EXPECT_NEAR(s.z_down,0.0F,0.01F);for(float p:ekf.covariance())EXPECT_GT(p,0.0F);}
TEST(EkfCore, BarometerUpdateConvergesAndRejectsBadInputs){shahbaz::modules::ekf::EkfCore ekf;for(int i=0;i<50;++i)ASSERT_TRUE(ekf.update_baro(-1.0F,0.05F));EXPECT_LT(ekf.state().z_down,0.0F);const float z=ekf.state().z_down;EXPECT_FALSE(ekf.update_baro(NAN,0.1F));EXPECT_FLOAT_EQ(ekf.state().z_down,z);EXPECT_TRUE(ekf.zero_gyro_update({0.01F,0,0},0.01F));EXPECT_GT(ekf.state().gyro_bias[0],0.0F);}
