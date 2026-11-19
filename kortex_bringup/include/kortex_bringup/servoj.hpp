#ifndef KORTEX_BRINGUP__SERVOJ_HPP_
#define KORTEX_BRINGUP__SERVOJ_HPP_

#include <vector>

namespace kortex_bringup
{

struct ServoJParameters
{
  double dt{0.03};
  double lookahead_time{0.1};
  double gain{300.0};
};

// Resolve each field independently. Valid topic values always take precedence.
ServoJParameters resolve_servoj_parameters(
  const ServoJParameters & requested, const ServoJParameters & defaults);

// Software stand-in for UR servoj, running on the 1 kHz position interface.
// dt is the execution time of one target. lookahead_time smooths the blend.
// gain scales the tracking time constant: at gain 300, tau equals lookahead_time.
class ServoJController
{
public:
  void reset(const std::vector<double> & position);

  void set_target(
    const std::vector<double> & target,
    double now_sec,
    double dt,
    double lookahead_time,
    double gain);

  // Writes the filtered, velocity-limited, and joint-limited command.
  void update(
    double now_sec,
    double cycle_dt,
    const std::vector<double> & max_velocity,
    const std::vector<double> & lower,
    const std::vector<double> & upper,
    std::vector<double> & position_command,
    std::vector<bool> & saturated);

  const std::vector<double> & command() const {return q_command_;}

private:
  std::vector<double> q_command_;
  std::vector<double> q_blend_start_;
  std::vector<double> q_target_;
  double t0_{0.0};
  double dt_{0.03};
  double lookahead_time_{0.1};
  double gain_{300.0};
  bool have_target_{false};
};

}  // namespace kortex_bringup

#endif  // KORTEX_BRINGUP__SERVOJ_HPP_
