// Adapted from kortex_bringup_api (Apache-2.0); control equations preserved.
#ifndef KORTEX_BRINGUP__CARTESIAN_IMPEDANCE_CONTROLLER_HPP_
#define KORTEX_BRINGUP__CARTESIAN_IMPEDANCE_CONTROLLER_HPP_

#include <array>
#include <string>

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/spatial/se3.hpp>

namespace kortex_bringup
{

class CartesianImpedanceController
{
public:
  static constexpr int kArmDof = 7;
  using Vector7d = Eigen::Matrix<double, kArmDof, 1>;
  using Vector6d = Eigen::Matrix<double, 6, 1>;

  struct Gains
  {
    Vector6d stiffness;
    Vector6d damping;
    double nullspace_stiffness{5.0};
    double nullspace_damping{4.47213595499958};
    double pseudoinverse_damping{1.0e-4};
  };

  CartesianImpedanceController(
    const std::string & urdf_path,
    const std::string & control_frame,
    const Gains & gains);

  void reset(const Vector7d & joint_positions, const pinocchio::SE3 & desired_pose);
  void setDesiredPose(const pinocchio::SE3 & desired_pose);

  Vector7d computeTorque(
    const Vector7d & joint_positions,
    const Vector7d & joint_velocities);

  pinocchio::SE3 computePose(const Vector7d & joint_positions);
  Eigen::VectorXd configurationFromJointAngles(const Vector7d & joint_positions) const;

  const pinocchio::SE3 & currentPose() const;
  const pinocchio::Model & model() const;
  pinocchio::FrameIndex controlFrameId() const;

  static double wrapToPi(double radians);

private:
  static pinocchio::Model buildArmModel(const std::string & urdf_path);

  pinocchio::Model model_;
  pinocchio::Data data_;
  pinocchio::FrameIndex control_frame_id_;
  Gains gains_;
  Eigen::VectorXd neutral_configuration_;
  Eigen::VectorXd posture_reference_;
  pinocchio::SE3 desired_pose_;
  pinocchio::SE3 current_pose_;
  bool initialized_{false};
};

}  // namespace kortex_bringup

#endif  // KORTEX_BRINGUP__CARTESIAN_IMPEDANCE_CONTROLLER_HPP_
