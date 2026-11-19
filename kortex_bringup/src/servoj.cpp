#include "kortex_bringup/servoj.hpp"

#include <algorithm>
#include <cmath>

namespace kortex_bringup
{

ServoJParameters resolve_servoj_parameters(
  const ServoJParameters & requested, const ServoJParameters & defaults)
{
  const auto select = [](double value, double fallback) {
      return std::isfinite(value) && value > 0.0 ? value : fallback;
    };
  return {
    select(requested.dt, defaults.dt),
    select(requested.lookahead_time, defaults.lookahead_time),
    select(requested.gain, defaults.gain)};
}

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
  if (have_target_) {
    // Continue from the previous interpolated reference, not the lagging
    // filtered output. Restarting at q_command_ would drive the filter's
    // position error (and hence velocity) to zero on every incoming packet.
    const double u = std::clamp((now_sec - t0_) / dt_, 0.0, 1.0);
    for (std::size_t i = 0; i < target.size(); ++i) {
      q_blend_start_[i] += u * (q_target_[i] - q_blend_start_[i]);
    }
  } else {
    q_blend_start_ = q_command_;
  }
  q_target_ = target;
  t0_ = now_sec;
  const auto parameters = resolve_servoj_parameters({dt, lookahead_time, gain}, {});
  dt_ = parameters.dt;
  lookahead_time_ = parameters.lookahead_time;
  gain_ = parameters.gain;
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
