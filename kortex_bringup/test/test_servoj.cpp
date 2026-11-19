#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "kortex_bringup/servoj.hpp"

TEST(ServoJ, DefaultGainTracksWithTheLookaheadTimeConstant)
{
  kortex_bringup::ServoJController controller;
  controller.reset({0.0});
  controller.set_target({1.0}, 0.0, 0.001, 0.1, 300.0);

  const std::vector<double> velocity{100.0};
  const std::vector<double> lower{-10.0};
  const std::vector<double> upper{10.0};
  std::vector<double> command;
  std::vector<bool> saturated;
  for (int step = 1; step <= 100; ++step) {
    controller.update(0.001 * step, 0.001, velocity, lower, upper, command, saturated);
  }
  EXPECT_NEAR(command[0], 1.0 - std::exp(-1.0), 1e-6);
  EXPECT_FALSE(saturated[0]);
}

TEST(ServoJ, VelocityAndPositionLimitsBind)
{
  kortex_bringup::ServoJController controller;
  controller.reset({0.0});
  controller.set_target({2.0}, 0.0, 0.001, 0.001, 3000.0);

  std::vector<double> command;
  std::vector<bool> saturated;
  controller.update(0.001, 0.001, {0.5}, {-10.0}, {10.0}, command, saturated);
  EXPECT_NEAR(command[0], 0.0005, 1e-9);

  controller.reset({0.2});
  controller.set_target({1.0}, 0.0, 0.001, 0.001, 3000.0);
  controller.update(0.001, 0.001, {100.0}, {-0.1}, {0.25}, command, saturated);
  EXPECT_NEAR(command[0], 0.25, 1e-9);
  EXPECT_TRUE(saturated[0]);
}

TEST(ServoJ, HoldsTheResetPositionUntilATargetArrives)
{
  kortex_bringup::ServoJController controller;
  controller.reset({0.4, -0.2});
  std::vector<double> command;
  std::vector<bool> saturated;
  controller.update(1.0, 0.001, {1.0, 1.0}, {-1.0, -1.0}, {1.0, 1.0}, command, saturated);
  EXPECT_NEAR(command[0], 0.4, 1e-12);
  EXPECT_NEAR(command[1], -0.2, 1e-12);
}
