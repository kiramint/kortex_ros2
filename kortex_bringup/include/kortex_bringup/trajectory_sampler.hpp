#ifndef KORTEX_BRINGUP__TRAJECTORY_SAMPLER_HPP_
#define KORTEX_BRINGUP__TRAJECTORY_SAMPLER_HPP_

#include <string>
#include <vector>

namespace kortex_bringup
{

struct TrajectoryPoint
{
  double time_from_start{0.0};
  std::vector<double> positions;
  std::vector<double> velocities;
};

enum class TrajectoryCheck
{
  Ok,
  Empty,
  TimeNotIncreasing,
  SizeMismatch,
  PositionOutOfRange,
};

struct PreparedTrajectory
{
  std::vector<double> times;
  std::vector<std::vector<double>> positions;
  std::vector<std::vector<double>> velocities;
  TrajectoryCheck check{TrajectoryCheck::Empty};
  std::string detail;
};

PreparedTrajectory prepare_trajectory(
  const std::vector<TrajectoryPoint> & points,
  std::size_t dof,
  const std::vector<double> & lower,
  const std::vector<double> & upper);

// Cubic Hermite sample. Before the first point and after the last point the
// position is held and the velocity is zero.
bool sample_trajectory(
  const PreparedTrajectory & trajectory,
  double time_from_start,
  std::vector<double> & position,
  std::vector<double> & velocity);

const char * trajectory_check_name(TrajectoryCheck check);

}  // namespace kortex_bringup

#endif  // KORTEX_BRINGUP__TRAJECTORY_SAMPLER_HPP_
