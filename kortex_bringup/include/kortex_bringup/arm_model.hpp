#ifndef KORTEX_BRINGUP__ARM_MODEL_HPP_
#define KORTEX_BRINGUP__ARM_MODEL_HPP_

#include <string>

#include <pinocchio/multibody/model.hpp>

namespace kortex_bringup
{

// Magnitude of gravity for an upright base. URDF +Z is up, so gravity is -Z.
inline constexpr double kUprightGravity = 9.81;

// Lock every joint except joint_1..7 or gen3_joint_1..7 at the URDF neutral
// configuration. Locked gripper inertia stays in the reduced model.
// No friction or payload is added.
pinocchio::Model buildReducedArmModel(const std::string & urdf_path);

}  // namespace kortex_bringup

#endif  // KORTEX_BRINGUP__ARM_MODEL_HPP_
