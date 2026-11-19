#ifndef KORTEX_BRINGUP__CARTESIAN_SAFETY_HPP_
#define KORTEX_BRINGUP__CARTESIAN_SAFETY_HPP_
#include <cmath>
#include <stdexcept>
#include "kortex_bringup/cartesian_control.hpp"
#include "kortex_bringup/hardware_client.hpp"
namespace kortex_bringup
{
inline void validate_cartesian_feedback(const CycleFeedback & feedback)
{
  if (feedback.actuators.size() != 7) {throw std::runtime_error("expected feedback from 7 actuators");}
  if (feedback.base_fault_a || feedback.base_fault_b) {throw std::runtime_error("Kortex base fault");}
  for (const auto & actuator : feedback.actuators) {
    if (actuator.fault_a || actuator.fault_b) {throw std::runtime_error("Kortex actuator fault");}
    if (!std::isfinite(actuator.position_deg) || !std::isfinite(actuator.velocity_deg_s) ||
      !std::isfinite(actuator.torque_nm)) {throw std::runtime_error("nonfinite actuator feedback");}
  }
}
inline JointVector limit_cartesian_torque(const JointVector & torque, const JointVector & limit)
{
  if (!torque.allFinite() || !limit.allFinite() || (limit.array() <= 0).any()) {
    throw std::runtime_error("invalid Cartesian torque or effort limit");
  }
  return torque.cwiseMax(-limit).cwiseMin(limit);
}
}  // namespace kortex_bringup
#endif
