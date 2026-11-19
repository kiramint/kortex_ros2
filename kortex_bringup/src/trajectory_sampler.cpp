#include "kortex_bringup/trajectory_sampler.hpp"

#include <cmath>
#include <sstream>

namespace kortex_bringup
{
namespace
{
constexpr double kLimitEpsilon = 1e-3;

std::vector<double> estimate_velocity(
  const std::vector<double> & times,
  const std::vector<std::vector<double>> & positions,
  const std::vector<char> & has_velocity,
  const std::vector<std::vector<double>> & given,
  std::size_t index)
{
  if (has_velocity[index]) {
    return given[index];
  }
  const std::size_t dof = positions[index].size();
  std::vector<double> velocity(dof, 0.0);
  const std::size_t last = times.size() - 1;
  for (std::size_t joint = 0; joint < dof; ++joint) {
    if (times.size() == 1) {
      velocity[joint] = 0.0;
    } else if (index == 0) {
      const double dt = times[1] - times[0];
      velocity[joint] = dt > 0.0 ? (positions[1][joint] - positions[0][joint]) / dt : 0.0;
    } else if (index == last) {
      const double dt = times[last] - times[last - 1];
      velocity[joint] =
        dt > 0.0 ? (positions[last][joint] - positions[last - 1][joint]) / dt : 0.0;
    } else {
      const double dt = times[index + 1] - times[index - 1];
      velocity[joint] =
        dt > 0.0 ? (positions[index + 1][joint] - positions[index - 1][joint]) / dt : 0.0;
    }
  }
  return velocity;
}
}  // namespace

const char * trajectory_check_name(TrajectoryCheck check)
{
  switch (check) {
    case TrajectoryCheck::Ok:
      return "ok";
    case TrajectoryCheck::Empty:
      return "empty";
    case TrajectoryCheck::TimeNotIncreasing:
      return "time_not_increasing";
    case TrajectoryCheck::SizeMismatch:
      return "size_mismatch";
    case TrajectoryCheck::PositionOutOfRange:
      return "position_out_of_range";
  }
  return "unknown";
}

PreparedTrajectory prepare_trajectory(
  const std::vector<TrajectoryPoint> & points,
  std::size_t dof,
  const std::vector<double> & lower,
  const std::vector<double> & upper)
{
  PreparedTrajectory prepared;
  if (points.empty() || dof == 0) {
    prepared.check = TrajectoryCheck::Empty;
    prepared.detail = "trajectory has no points";
    return prepared;
  }
  if (lower.size() != dof || upper.size() != dof) {
    prepared.check = TrajectoryCheck::SizeMismatch;
    prepared.detail = "joint limit size does not match the arm";
    return prepared;
  }

  prepared.times.reserve(points.size());
  prepared.positions.reserve(points.size());
  std::vector<char> has_velocity(points.size(), 0);
  std::vector<std::vector<double>> given(points.size());

  for (std::size_t i = 0; i < points.size(); ++i) {
    const TrajectoryPoint & point = points[i];
    if (point.positions.size() != dof) {
      prepared.check = TrajectoryCheck::SizeMismatch;
      prepared.detail = "point positions do not match the joint count";
      return prepared;
    }
    if (!point.velocities.empty() && point.velocities.size() != dof) {
      prepared.check = TrajectoryCheck::SizeMismatch;
      prepared.detail = "point velocities do not match the joint count";
      return prepared;
    }
    if (i > 0 && point.time_from_start <= points[i - 1].time_from_start) {
      prepared.check = TrajectoryCheck::TimeNotIncreasing;
      prepared.detail = "time_from_start must increase";
      return prepared;
    }
    for (std::size_t joint = 0; joint < dof; ++joint) {
      const double position = point.positions[joint];
      if (position < lower[joint] - kLimitEpsilon || position > upper[joint] + kLimitEpsilon) {
        prepared.check = TrajectoryCheck::PositionOutOfRange;
        std::ostringstream message;
        message << "joint " << joint << " position " << position << " is outside ["
                << lower[joint] << ", " << upper[joint] << "]";
        prepared.detail = message.str();
        return prepared;
      }
    }
    prepared.times.push_back(point.time_from_start);
    prepared.positions.push_back(point.positions);
    has_velocity[i] = point.velocities.empty() ? 0 : 1;
    given[i] = point.velocities;
  }

  prepared.velocities.resize(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    prepared.velocities[i] = estimate_velocity(
      prepared.times, prepared.positions, has_velocity, given, i);
  }
  prepared.check = TrajectoryCheck::Ok;
  return prepared;
}

bool sample_trajectory(
  const PreparedTrajectory & trajectory,
  double time_from_start,
  std::vector<double> & position,
  std::vector<double> & velocity)
{
  if (trajectory.check != TrajectoryCheck::Ok || trajectory.times.empty()) {
    return false;
  }
  const std::size_t dof = trajectory.positions.front().size();
  position.assign(dof, 0.0);
  velocity.assign(dof, 0.0);

  if (time_from_start <= trajectory.times.front()) {
    position = trajectory.positions.front();
    return true;
  }
  if (time_from_start >= trajectory.times.back()) {
    position = trajectory.positions.back();
    return true;
  }

  std::size_t index = 0;
  while (index + 1 < trajectory.times.size() && trajectory.times[index + 1] < time_from_start) {
    ++index;
  }
  const double t0 = trajectory.times[index];
  const double t1 = trajectory.times[index + 1];
  const double duration = t1 - t0;
  const double s = duration > 0.0 ? (time_from_start - t0) / duration : 1.0;
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
  const double h10 = s3 - 2.0 * s2 + s;
  const double h01 = -2.0 * s3 + 3.0 * s2;
  const double h11 = s3 - s2;
  const double dh00 = 6.0 * s2 - 6.0 * s;
  const double dh10 = 3.0 * s2 - 4.0 * s + 1.0;
  const double dh01 = -6.0 * s2 + 6.0 * s;
  const double dh11 = 3.0 * s2 - 2.0 * s;

  for (std::size_t joint = 0; joint < dof; ++joint) {
    const double p0 = trajectory.positions[index][joint];
    const double p1 = trajectory.positions[index + 1][joint];
    const double v0 = trajectory.velocities[index][joint];
    const double v1 = trajectory.velocities[index + 1][joint];
    position[joint] = h00 * p0 + h10 * duration * v0 + h01 * p1 + h11 * duration * v1;
    velocity[joint] =
      (dh00 * p0 + dh10 * duration * v0 + dh01 * p1 + dh11 * duration * v1) / duration;
  }
  return true;
}

}  // namespace kortex_bringup
