#include "kortex_bringup/arm_model.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace kortex_bringup
{

namespace
{

constexpr int kArmDof = 7;

// gen3_only.urdf uses joint_1..7. gen3_2f85.urdf prefixes those names.
int armJointIndex(const std::string & name)
{
  for (int index = 1; index <= kArmDof; ++index) {
    const std::string suffix = "joint_" + std::to_string(index);
    if (name == suffix || name == "gen3_" + suffix) {
      return index;
    }
  }
  return 0;
}

std::string jointNameList(const pinocchio::Model & model)
{
  std::string names;
  for (pinocchio::JointIndex joint_id = 1;
    joint_id < static_cast<pinocchio::JointIndex>(model.njoints); ++joint_id)
  {
    if (!names.empty()) {
      names += ", ";
    }
    names += model.names[joint_id];
  }
  return names;
}

}  // namespace

pinocchio::Model buildReducedArmModel(const std::string & urdf_path)
{
  pinocchio::Model full_model;
  pinocchio::urdf::buildModel(urdf_path, full_model);

  std::vector<pinocchio::JointIndex> joints_to_lock;
  for (pinocchio::JointIndex joint_id = 1;
    joint_id < static_cast<pinocchio::JointIndex>(full_model.njoints); ++joint_id)
  {
    if (armJointIndex(full_model.names[joint_id]) == 0) {
      joints_to_lock.push_back(joint_id);
    }
  }

  const Eigen::VectorXd reference_configuration = pinocchio::neutral(full_model);
  pinocchio::Model arm_model = pinocchio::buildReducedModel(
    full_model, joints_to_lock, reference_configuration);

  if (arm_model.nv != kArmDof || arm_model.njoints != kArmDof + 1) {
    throw std::runtime_error(
            "Expected a 7-DoF reduced arm model, got nv=" + std::to_string(arm_model.nv) +
            " from joints: " + jointNameList(full_model));
  }
  for (int index = 1; index <= kArmDof; ++index) {
    if (armJointIndex(arm_model.names[static_cast<std::size_t>(index)]) != index) {
      throw std::runtime_error(
              "Reduced joint " + std::to_string(index) + " is '" +
              arm_model.names[static_cast<std::size_t>(index)] +
              "', expected joint_" + std::to_string(index) +
              " or gen3_joint_" + std::to_string(index));
    }
  }

  arm_model.gravity.setZero();
  arm_model.gravity.linear(Eigen::Vector3d(0.0, 0.0, -kUprightGravity));
  return arm_model;
}

}  // namespace kortex_bringup
