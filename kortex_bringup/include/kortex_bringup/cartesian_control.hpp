#ifndef KORTEX_BRINGUP__CARTESIAN_CONTROL_HPP_
#define KORTEX_BRINGUP__CARTESIAN_CONTROL_HPP_

#include <array>
#include <memory>
#include <string>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "kortex_bringup/servoj.hpp"

namespace kortex_bringup
{
using JointVector = Eigen::Matrix<double, 7, 1>;
struct CartesianPose
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
};

struct ImpedanceGains
{
  std::array<double, 6> stiffness{{500, 500, 500, 100, 100, 100}};
  std::array<double, 6> damping{{20, 20, 20, 4.472135955, 4.472135955, 4.472135955}};
  double nullspace_stiffness{5.0};
  double nullspace_damping{4.472135955};
  double pseudoinverse_damping{0.0001};
};

struct IKOptions
{
  int max_iterations{12};
  double timeout{0.0006};
  double position_tolerance{0.0001};
  double orientation_tolerance{0.001};
  double damping{0.001};
};

// Copyable so a failed IK or velocity-bound proposal can be rolled back.
class CartesianReference
{
public:
  void reset(const CartesianPose & pose);
  void set_target(const CartesianPose & pose, const ServoJParameters & parameters);
  CartesianPose advance(double dt);
  const CartesianPose & pose() const {return filtered_;}
private:
  CartesianPose start_, target_, reference_, filtered_;
  ServoJParameters parameters_;
  double elapsed_{0.0};
};

// Owned and used only by the cyclic thread after startup. Pinocchio stays out
// of the ROS node's headers; ROS callbacks only copy validated command values.
class CartesianControl
{
public:
  CartesianControl(const std::string & urdf, const std::string & frame,
    const ImpedanceGains & gains, const IKOptions & ik,
    const JointVector & lower, const JointVector & upper,
    const std::string & base_frame = "gen3_base_link");
  ~CartesianControl();
  CartesianControl(const CartesianControl &) = delete;
  CartesianControl & operator=(const CartesianControl &) = delete;
  CartesianPose forward(const JointVector & q);
  void initialize(const JointVector & q);
  void reset_reference(const JointVector & q);
  void set_target(const CartesianPose & pose, const ServoJParameters & parameters);
  JointVector impedance(const JointVector & q, const JointVector & dq, double dt);
  bool position_step(double dt, const JointVector & previous,
    const JointVector & max_velocity, JointVector & output);
  bool inverse(const CartesianPose & target, const JointVector & seed, JointVector & output);
  std::vector<JointVector> analytic_candidates(const CartesianPose & target, const JointVector & seed);
  CartesianPose reference_pose() const;
  CartesianPose current_pose() const;
  const std::string & last_ik_error() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

bool valid_pose(const CartesianPose & pose);
}  // namespace kortex_bringup
#endif
