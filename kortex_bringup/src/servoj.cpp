#include "kortex_bringup/servoj.hpp"

#include <algorithm>
#include <cmath>

namespace kortex_bringup
{

void ServoJController::reset(const std::vector<double> & position)
{
  q_command_ = position;
  q_blend_start_ = position;
  q_target_ = position;
  have_target_ = false;
}

void ServoJController::set_target(
  const std::vector<double> & target,
  double now_sec,
  double dt,
  double lookahead_time,
  double gain)
{
  if (q_command_.size() != target.size()) {
    reset(target);
  }
  q_blend_start_ = q_command_;
  q_target_ = target;
  t0_ = now_sec;
  dt_ = dt > 0.0 ? dt : 0.001;
  lookahead_time_ = lookahead_time > 0.0 ? lookahead_time : 0.1;
  gain_ = gain > 0.0 ? gain : 300.0;
  have_target_ = true;
}

void ServoJController::update(
  double now_sec,
  double cycle_dt,
  const std::vector<double> & max_velocity,
  const std::vector<double> & lower,
  const std::vector<double> & upper,
  std::vector<double> & position_command,
  std::vector<bool> & saturated)
{
  const std::size_t n = q_command_.size();
  position_command.resize(n);
  saturated.assign(n, false);
  if (!have_target_ || cycle_dt <= 0.0) {
    position_command = q_command_;
    return;
  }

  const double elapsed = std::max(0.0, now_sec - t0_);
  const double u = std::clamp(elapsed / dt_, 0.0, 1.0);
  const double tau = std::max(lookahead_time_ * (300.0 / gain_), 1e-4);
  const double alpha = 1.0 - std::exp(-cycle_dt / tau);

  for (std::size_t i = 0; i < n; ++i) {
    const double reference = q_blend_start_[i] + u * (q_target_[i] - q_blend_start_[i]);
    double command = q_command_[i] + alpha * (reference - q_command_[i]);
    if (i < max_velocity.size() && max_velocity[i] > 0.0) {
      const double step = max_velocity[i] * cycle_dt;
      command = std::clamp(command, q_command_[i] - step, q_command_[i] + step);
    }
    if (i < lower.size() && i < upper.size()) {
      const double limited = std::clamp(command, lower[i], upper[i]);
      saturated[i] = limited != command;
      command = limited;
    }
    q_command_[i] = command;
    position_command[i] = command;
  }
}

}  // namespace kortex_bringup
