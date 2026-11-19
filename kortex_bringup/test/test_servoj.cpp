#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "kortex_bringup/servoj.hpp"

TEST(ServoJ, TopicParametersOverrideDefaultsIndependently)
{
  const kortex_bringup::ServoJParameters defaults{0.03, 0.1, 300.0};
  auto resolved = kortex_bringup::resolve_servoj_parameters({0.02, 0.2, 500.0}, defaults);
  EXPECT_DOUBLE_EQ(resolved.dt, 0.02);
  EXPECT_DOUBLE_EQ(resolved.lookahead_time, 0.2);
  EXPECT_DOUBLE_EQ(resolved.gain, 500.0);
  resolved = kortex_bringup::resolve_servoj_parameters({0.0, 0.2, -1.0}, defaults);
  EXPECT_DOUBLE_EQ(resolved.dt, 0.03);
  EXPECT_DOUBLE_EQ(resolved.lookahead_time, 0.2);
  EXPECT_DOUBLE_EQ(resolved.gain, 300.0);
  resolved = kortex_bringup::resolve_servoj_parameters({0.02, 0.0, 500.0}, defaults);
  EXPECT_DOUBLE_EQ(resolved.dt, 0.02);
  EXPECT_DOUBLE_EQ(resolved.lookahead_time, 0.1);
  EXPECT_DOUBLE_EQ(resolved.gain, 500.0);
  // ROS numeric fields default to zero; the controller parameter struct has
  // useful defaults, so explicitly exercise a completely omitted message.
  resolved = kortex_bringup::resolve_servoj_parameters({0.0, 0.0, 0.0}, defaults);
  EXPECT_DOUBLE_EQ(resolved.dt, 0.03);
  EXPECT_DOUBLE_EQ(resolved.lookahead_time, 0.1);
  EXPECT_DOUBLE_EQ(resolved.gain, 300.0);
}

TEST(ServoJ, NonfiniteParametersUseDefaults)
{
  const auto resolved = kortex_bringup::resolve_servoj_parameters(
    {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}, {});
  EXPECT_DOUBLE_EQ(resolved.dt, 0.03);
  EXPECT_DOUBLE_EQ(resolved.lookahead_time, 0.1);
  EXPECT_DOUBLE_EQ(resolved.gain, 300.0);
}

TEST(ServoJ, StreamingTargetsDoNotResetVelocityAtEachPacket)
{
  kortex_bringup::ServoJController controller;
  controller.reset({0.0});
  std::vector<double> command;
  std::vector<bool> saturated;
  double previous = 0.0;
  double min_velocity = 100.0;
  double max_velocity = 0.0;
  int packet = -1;
  for (int step = 0; step <= 3000; ++step) {
    const double now = step * 0.001;
    const int next_packet = static_cast<int>(now * 33.0 + 1e-9);
    if (next_packet != packet) {
      packet = next_packet;
      controller.set_target({0.5 * now}, now, 1.0 / 33.0, 0.1, 500.0);
    }
    controller.update(now, 0.001, {2.0}, {-10.0}, {10.0}, command, saturated);
    const double velocity = (command[0] - previous) / 0.001;
    previous = command[0];
    if (step > 1000) {
      min_velocity = std::min(min_velocity, velocity);
      max_velocity = std::max(max_velocity, velocity);
    }
  }
  EXPECT_GT(min_velocity, 0.49);
  EXPECT_LT(max_velocity, 0.51);
}

TEST(ServoJ, EarlyRetargetPreservesReferenceAndStoppedStreamConverges)
{
  kortex_bringup::ServoJController uninterrupted;
  kortex_bringup::ServoJController retargeted;
  uninterrupted.reset({0.0});
  retargeted.reset({0.0});
  uninterrupted.set_target({1.0}, 0.0, 0.1, 0.1, 300.0);
  retargeted.set_target({1.0}, 0.0, 0.1, 0.1, 300.0);
  std::vector<double> a, b;
  std::vector<bool> saturated;
  for (int step = 1; step <= 49; ++step) {
    uninterrupted.update(step * 0.001, 0.001, {100.0}, {-10.0}, {10.0}, a, saturated);
    retargeted.update(step * 0.001, 0.001, {100.0}, {-10.0}, {10.0}, b, saturated);
  }
  retargeted.set_target({-0.2}, 0.05, 0.03, 0.1, 300.0);
  uninterrupted.update(0.05, 0.001, {100.0}, {-10.0}, {10.0}, a, saturated);
  retargeted.update(0.05, 0.001, {100.0}, {-10.0}, {10.0}, b, saturated);
  EXPECT_NEAR(a[0], b[0], 1e-12);
  for (int step = 51; step <= 2000; ++step) {
    retargeted.update(step * 0.001, 0.001, {100.0}, {-10.0}, {10.0}, b, saturated);
  }
  EXPECT_NEAR(b[0], -0.2, 1e-7);
  retargeted.reset({0.4});
  retargeted.set_target({0.5}, 3.0, 0.03, 0.1, 300.0);
  retargeted.update(3.0, 0.001, {100.0}, {-10.0}, {10.0}, b, saturated);
  EXPECT_DOUBLE_EQ(b[0], 0.4);
}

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
