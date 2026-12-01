#include "kortex_bringup/arm_model.hpp"
#include "kortex_bringup/ee_force_estimator.hpp"

#include <cmath>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>

namespace kortex_bringup
{

EndEffectorForceEstimator::EndEffectorForceEstimator(
  const std::string & urdf_path,
  const std::string & estimation_frame,
  const double jacobian_damping)
: model_(buildReducedArmModel(urdf_path)),
  data_(model_),
  frame_id_(0),
  neutral_configuration_(pinocchio::neutral(model_)),
  jacobian_damping_(jacobian_damping)
{
  if (!std::isfinite(jacobian_damping_) || jacobian_damping_ <= 0.0) {
    throw std::invalid_argument("Jacobian damping must be finite and positive");
  }
  if (estimation_frame.empty() || !model_.existFrame(estimation_frame)) {
    throw std::runtime_error("Estimation frame not found in URDF: " + estimation_frame);
  }
  frame_id_ = model_.getFrameId(estimation_frame);
}

Eigen::VectorXd EndEffectorForceEstimator::configurationFromJointAngles(
  const Vector7d & joint_positions) const
{
  return pinocchio::integrate(model_, neutral_configuration_, joint_positions);
}

std::optional<EndEffectorForceEstimator::Result> EndEffectorForceEstimator::estimate(
  const Vector7d & joint_positions,
  const Vector7d & joint_velocities,
  const Vector7d & joint_accelerations,
  const Vector7d & measured_torque) const
{
  if (!joint_positions.allFinite() || !joint_velocities.allFinite() ||
    !joint_accelerations.allFinite() || !measured_torque.allFinite())
  {
    return std::nullopt;
  }

  const Eigen::VectorXd q = configurationFromJointAngles(joint_positions);
  // F_ext is the wrench applied at the estimation frame, expressed in that frame.
  // Kinova reports the torque applied on the actuator, opposite RNEA.
  const Vector7d model_torque = pinocchio::rnea(
    model_, data_, q, joint_velocities, joint_accelerations);
  if (!model_torque.allFinite()) {
    return std::nullopt;
  }
  const Vector7d external_torque = model_torque + measured_torque;

  pinocchio::computeJointJacobians(model_, data_, q);
  Eigen::Matrix<double, 6, kArmDof> jacobian;
  jacobian.setZero();
  pinocchio::getFrameJacobian(
    model_, data_, frame_id_, pinocchio::LOCAL, jacobian);
  if (!jacobian.allFinite()) {
    return std::nullopt;
  }

  Eigen::Matrix<double, 6, 6> normal_equation = jacobian * jacobian.transpose();
  normal_equation.diagonal().array() += jacobian_damping_ * jacobian_damping_;
  const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> factorization(normal_equation);
  if (factorization.info() != Eigen::Success) {
    return std::nullopt;
  }

  Result result;
  result.wrench = factorization.solve(jacobian * external_torque);
  if (!result.wrench.allFinite()) {
    return std::nullopt;
  }
  result.force_magnitude = result.wrench.head<3>().norm();
  return result;
}

const pinocchio::Model & EndEffectorForceEstimator::model() const
{
  return model_;
}

pinocchio::FrameIndex EndEffectorForceEstimator::frameId() const
{
  return frame_id_;
}

}  // namespace kortex_bringup
