#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "kortex_bringup/trajectory_sampler.hpp"

namespace
{
kortex_bringup::TrajectoryPoint point(double time, std::vector<double> position)
{
  kortex_bringup::TrajectoryPoint sample;
  sample.time_from_start = time;
  sample.positions = std::move(position);
  return sample;
}
}  // namespace

TEST(Trajectory, SamplesTheMidpointOfAStraightSegment)
{
  const std::vector<double> lower{-2.0};
  const std::vector<double> upper{2.0};
  const auto prepared = kortex_bringup::prepare_trajectory(
    {point(0.0, {0.0}), point(1.0, {1.0})}, 1, lower, upper);
  ASSERT_EQ(prepared.check, kortex_bringup::TrajectoryCheck::Ok);

  std::vector<double> position;
  std::vector<double> velocity;
  ASSERT_TRUE(kortex_bringup::sample_trajectory(prepared, 0.5, position, velocity));
  EXPECT_NEAR(position[0], 0.5, 1e-9);
  EXPECT_NEAR(velocity[0], 1.0, 1e-9);

  ASSERT_TRUE(kortex_bringup::sample_trajectory(prepared, -1.0, position, velocity));
  EXPECT_NEAR(position[0], 0.0, 1e-12);
  ASSERT_TRUE(kortex_bringup::sample_trajectory(prepared, 2.0, position, velocity));
  EXPECT_NEAR(position[0], 1.0, 1e-12);
  EXPECT_NEAR(velocity[0], 0.0, 1e-12);
}

TEST(Trajectory, RejectsTimeThatGoesBackwardsAndPointsOutsideTheLimits)
{
  const std::vector<double> lower{-1.0};
  const std::vector<double> upper{1.0};
  const auto backwards = kortex_bringup::prepare_trajectory(
    {point(0.2, {0.0}), point(0.1, {0.2})}, 1, lower, upper);
  EXPECT_EQ(backwards.check, kortex_bringup::TrajectoryCheck::TimeNotIncreasing);

  const auto outside = kortex_bringup::prepare_trajectory(
    {point(0.0, {0.0}), point(1.0, {1.5})}, 1, lower, upper);
  EXPECT_EQ(outside.check, kortex_bringup::TrajectoryCheck::PositionOutOfRange);

  const auto mismatch = kortex_bringup::prepare_trajectory(
    {point(0.0, {0.0, 0.1})}, 1, lower, upper);
  EXPECT_EQ(mismatch.check, kortex_bringup::TrajectoryCheck::SizeMismatch);

  const auto empty = kortex_bringup::prepare_trajectory({}, 1, lower, upper);
  EXPECT_EQ(empty.check, kortex_bringup::TrajectoryCheck::Empty);
}
