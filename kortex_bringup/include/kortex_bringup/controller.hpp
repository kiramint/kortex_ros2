#ifndef KORTEX_BRINGUP__CONTROLLER_HPP_
#define KORTEX_BRINGUP__CONTROLLER_HPP_

#include <vector>

namespace kortex_bringup
{

// The 1 kHz loop is the only code that talks to Kortex.
// A controller reads this snapshot and writes one command vector.
// Add a controller by implementing one of the three interfaces below and
// calling it from the cyclic loop while that command mode is active.
struct JointStateView
{
  const std::vector<double> & position;
  const std::vector<double> & velocity;
  const std::vector<double> & effort;
};

enum class CommandMode
{
  Position,
  Velocity,
  Torque,
  CartesianImpedance,
};

class PositionController
{
public:
  virtual ~PositionController() = default;
  virtual void reset(const std::vector<double> & position) = 0;
  virtual void update(
    const JointStateView & state,
    double now_sec,
    double cycle_dt,
    std::vector<double> & position_command) = 0;
};

class VelocityController
{
public:
  virtual ~VelocityController() = default;
  virtual void reset() = 0;
  virtual void update(
    const JointStateView & state,
    double now_sec,
    double cycle_dt,
    std::vector<double> & velocity_command) = 0;
};

class TorqueController
{
public:
  virtual ~TorqueController() = default;
  virtual void reset() = 0;
  virtual void update(
    const JointStateView & state,
    double now_sec,
    double cycle_dt,
    std::vector<double> & torque_command) = 0;
};

}  // namespace kortex_bringup

#endif  // KORTEX_BRINGUP__CONTROLLER_HPP_
