#include <gtest/gtest.h>

#include "pca9685_hardware_interface/pwm_ticks.hpp"

using PiPCA9685::pwm_ticks;

TEST(PwmTicks, RoundsToTheNearestStep)
{
  EXPECT_EQ(pwm_ticks(1.5, 50.0), 307);      // 307.2
  EXPECT_EQ(pwm_ticks(1.650, 50.0), 338);    // 337.92: truncation gave 337
  EXPECT_EQ(pwm_ticks(1.6455, 50.0), 337);   // 337.0
}

TEST(PwmTicks, StaysInRange)
{
  EXPECT_EQ(pwm_ticks(-1.0, 50.0), 0);
  EXPECT_EQ(pwm_ticks(20.0, 50.0), 4095);    // 4096 would be the full-off bit
}

TEST(PwmTicks, ScalesWithTheFrequency)
{
  EXPECT_EQ(pwm_ticks(1.5, 100.0), 614);     // 614.4
}
