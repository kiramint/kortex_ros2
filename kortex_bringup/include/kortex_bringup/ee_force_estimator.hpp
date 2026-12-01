#ifndef KORTEX_BRINGUP__EE_FORCE_ESTIMATOR_HPP_
#define KORTEX_BRINGUP__EE_FORCE_ESTIMATOR_HPP_

#include <optional>
#include <string>

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace kortex_bringup
{

// Estimates the wrench applied by the environment on the URDF estimation frame.
// The wrench is expressed in that frame. Inertial parameters come only from the URDF.
class EndEffectorForceEstimator
{
public:
  static constexpr int kArmDof = 7;
  using Vector7d = Eigen::Matrix<double, kArmDof, 1>;
  using Vector6d = Eigen::Matrix<double, 6, 1>;

  struct Result
  {
    Vector6d wrench;
    double force_magnitude{0.0};
  };

  EndEffectorForceEstimator(
    const std::string & urdf_path,
    const std::string & estimation_frame,
    double jacobian_damping = 1.0e-4);

  // Joint vectors are in gen3_joint_1..7 order. Angles are radians.
  // measured_torque is the torque applied on the actuator, matching Kinova
  // Feedback.torque and /joint_states.effort. Pinocchio RNEA returns the
  // opposite actuator torque: rnea = -measured_torque + J^T F_ext.
  // Returns nullopt when an input is non-finite or the damped solve fails.
  std::optional<Result> estimate(
    const Vector7d & joint_positions,
    const Vector7d & joint_velocities,
    const Vector7d & joint_accelerations,
    const Vector7d & measured_torque) const;

  const pinocchio::Model & model() const;
  pinocchio::FrameIndex frameId() const;

private:
  Eigen::VectorXd configurationFromJointAngles(const Vector7d & joint_positions) const;

  pinocchio::Model model_;
  mutable pinocchio::Data data_;
  pinocchio::FrameIndex frame_id_;
  Eigen::VectorXd neutral_configuration_;
  double jacobian_damping_;
};

}  // namespace kortex_bringup

#endif  // KORTEX_BRINGUP__EE_FORCE_ESTIMATOR_HPP_
