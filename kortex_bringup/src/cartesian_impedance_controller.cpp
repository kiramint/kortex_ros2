// Adapted from kortex_bringup_api (Apache-2.0); control equations preserved.
#include "kortex_bringup/cartesian_impedance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <vector>

#include <Eigen/Cholesky>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>

namespace kortex_bringup
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

const std::unordered_set<std::string> kArmJointNames = {
  "gen3_joint_1", "gen3_joint_2", "gen3_joint_3", "gen3_joint_4",
  "gen3_joint_5", "gen3_joint_6", "gen3_joint_7"};

}  // namespace

pinocchio::Model CartesianImpedanceController::buildArmModel(const std::string & urdf_path)
{
  pinocchio::Model full_model;
  pinocchio::urdf::buildModel(urdf_path, full_model);

  std::vector<pinocchio::JointIndex> joints_to_lock;
  for (pinocchio::JointIndex joint_id = 1;
    joint_id < static_cast<pinocchio::JointIndex>(full_model.njoints); ++joint_id)
  {
    if (kArmJointNames.count(full_model.names[joint_id]) == 0) {
      joints_to_lock.push_back(joint_id);
    }
  }

  const Eigen::VectorXd reference_configuration = pinocchio::neutral(full_model);
  pinocchio::Model arm_model = pinocchio::buildReducedModel(
    full_model, joints_to_lock, reference_configuration);

  if (arm_model.nv != kArmDof) {
    throw std::runtime_error(
            "Expected a 7-DoF reduced arm model, got nv=" + std::to_string(arm_model.nv));
  }
  return arm_model;
}

CartesianImpedanceController::CartesianImpedanceController(
  const std::string & urdf_path,
  const std::string & control_frame,
  const Gains & gains)
: model_(buildArmModel(urdf_path)),
  data_(model_),
  control_frame_id_(model_.getFrameId(control_frame)),
  gains_(gains),
  neutral_configuration_(pinocchio::neutral(model_)),
  posture_reference_(neutral_configuration_),
  desired_pose_(pinocchio::SE3::Identity()),
  current_pose_(pinocchio::SE3::Identity())
{
  if (control_frame_id_ == static_cast<pinocchio::FrameIndex>(model_.nframes)) {
    throw std::runtime_error("Control frame not found in URDF: " + control_frame);
  }
  if ((gains_.stiffness.array() < 0.0).any() || (gains_.damping.array() < 0.0).any()) {
    throw std::invalid_argument("Cartesian stiffness and damping must be non-negative");
  }
  if (gains_.nullspace_stiffness < 0.0 || gains_.nullspace_damping < 0.0 ||
    gains_.pseudoinverse_damping <= 0.0)
  {
    throw std::invalid_argument("Nullspace gains must be non-negative and damping must be positive");
  }
}

Eigen::VectorXd CartesianImpedanceController::configurationFromJointAngles(
  const Vector7d & joint_positions) const
{
  return pinocchio::integrate(model_, neutral_configuration_, joint_positions);
}

void CartesianImpedanceController::reset(
  const Vector7d & joint_positions,
  const pinocchio::SE3 & desired_pose)
{
  posture_reference_ = configurationFromJointAngles(joint_positions);
  desired_pose_ = desired_pose;
  current_pose_ = desired_pose;
  initialized_ = true;
}

void CartesianImpedanceController::setDesiredPose(const pinocchio::SE3 & desired_pose)
{
  desired_pose_ = desired_pose;
}

pinocchio::SE3 CartesianImpedanceController::computePose(const Vector7d & joint_positions)
{
  const Eigen::VectorXd q = configurationFromJointAngles(joint_positions);
  pinocchio::forwardKinematics(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);
  current_pose_ = data_.oMf[control_frame_id_];
  return current_pose_;
}

CartesianImpedanceController::Vector7d CartesianImpedanceController::computeTorque(
  const Vector7d & joint_positions,
  const Vector7d & joint_velocities)
{
  if (!initialized_) {
    throw std::logic_error("Cartesian impedance controller must be reset before use");
  }

  const Eigen::VectorXd q = configurationFromJointAngles(joint_positions);
  const Eigen::VectorXd dq = joint_velocities;

  pinocchio::forwardKinematics(model_, data_, q, dq);
  pinocchio::computeJointJacobians(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);

  current_pose_ = data_.oMf[control_frame_id_];

  Eigen::Matrix<double, 6, kArmDof> jacobian;
  jacobian.setZero();
  pinocchio::getFrameJacobian(
    model_, data_, control_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED, jacobian);

  const pinocchio::Motion frame_velocity = pinocchio::getFrameVelocity(
    model_, data_, control_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED);

  Vector6d pose_error;
  pose_error.head<3>() = desired_pose_.translation() - current_pose_.translation();
  pose_error.tail<3>() = pinocchio::log3(
    desired_pose_.rotation() * current_pose_.rotation().transpose());

  Vector6d cartesian_wrench =
    gains_.stiffness.cwiseProduct(pose_error) -
    gains_.damping.cwiseProduct(frame_velocity.toVector());

  const Eigen::VectorXd nonlinear_effects = pinocchio::nonLinearEffects(model_, data_, q, dq);

  Eigen::Matrix<double, 6, 6> regularized_task_matrix = jacobian * jacobian.transpose();
  regularized_task_matrix.diagonal().array() +=
    gains_.pseudoinverse_damping * gains_.pseudoinverse_damping;

  const Eigen::Matrix<double, kArmDof, kArmDof> nullspace_projector =
    Eigen::Matrix<double, kArmDof, kArmDof>::Identity() -
    jacobian.transpose() * regularized_task_matrix.ldlt().solve(jacobian);

  const Eigen::VectorXd posture_error = pinocchio::difference(model_, q, posture_reference_);
  const Vector7d posture_torque =
    gains_.nullspace_stiffness * posture_error -
    gains_.nullspace_damping * joint_velocities;

  return jacobian.transpose() * cartesian_wrench + nonlinear_effects +
         nullspace_projector * posture_torque;
}

const pinocchio::SE3 & CartesianImpedanceController::currentPose() const
{
  return current_pose_;
}

const pinocchio::Model & CartesianImpedanceController::model() const
{
  return model_;
}

pinocchio::FrameIndex CartesianImpedanceController::controlFrameId() const
{
  return control_frame_id_;
}

double CartesianImpedanceController::wrapToPi(double radians)
{
  return std::remainder(radians, 2.0 * kPi);
}

}  // namespace kortex_bringup
