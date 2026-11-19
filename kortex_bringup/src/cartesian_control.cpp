#include "kortex_bringup/cartesian_control.hpp"
#include "kortex_bringup/cartesian_impedance_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <Eigen/Cholesky>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/spatial/explog.hpp>

namespace kortex_bringup
{
namespace
{
constexpr double pi = 3.14159265358979323846;
using Clock = std::chrono::steady_clock;
using Matrix67 = Eigen::Matrix<double, 6, 7>;
using Vector6 = Eigen::Matrix<double, 6, 1>;
CartesianPose from_se3(const pinocchio::SE3 & pose)
{
  return {pose.translation(), Eigen::Quaterniond(pose.rotation()).normalized()};
}
pinocchio::SE3 to_se3(const CartesianPose & pose)
{
  return {pose.orientation.normalized().toRotationMatrix(), pose.position};
}
CartesianPose blend(const CartesianPose & a, const CartesianPose & b, double u)
{
  return {a.position + u * (b.position - a.position), a.orientation.slerp(u, b.orientation).normalized()};
}
CartesianImpedanceController::Gains convert(const ImpedanceGains & value)
{
  CartesianImpedanceController::Gains result;
  for (int i = 0; i < 6; ++i) {
    if (!std::isfinite(value.stiffness[i]) || !std::isfinite(value.damping[i])) {
      throw std::invalid_argument("impedance gains must be finite");
    }
    result.stiffness[i] = value.stiffness[i];
    result.damping[i] = value.damping[i];
  }
  if (!std::isfinite(value.nullspace_stiffness) || !std::isfinite(value.nullspace_damping) ||
    !std::isfinite(value.pseudoinverse_damping))
  {
    throw std::invalid_argument("nullspace gains must be finite");
  }
  result.nullspace_stiffness = value.nullspace_stiffness;
  result.nullspace_damping = value.nullspace_damping;
  result.pseudoinverse_damping = value.pseudoinverse_damping;
  return result;
}
std::array<Eigen::Vector3d, 2> zyz(const Eigen::Matrix3d & rotation, double seed_a)
{
  const double b = std::acos(std::clamp(rotation(2, 2), -1.0, 1.0));
  double a, c;
  if (std::sin(b) > 1e-8) {
    a = std::atan2(rotation(1, 2), rotation(0, 2));
    c = std::atan2(rotation(2, 1), -rotation(2, 0));
  } else {
    a = seed_a;
    c = b < pi / 2 ? std::atan2(rotation(1, 0), rotation(0, 0)) - a :
      a - std::atan2(-rotation(1, 0), -rotation(0, 0));
  }
  return {{Eigen::Vector3d(a, b, c), Eigen::Vector3d(a + pi, -b, c + pi)}};
}
}  // namespace

bool valid_pose(const CartesianPose & pose)
{
  return pose.position.allFinite() && pose.orientation.coeffs().allFinite() &&
         std::isfinite(pose.orientation.norm()) && pose.orientation.norm() > 1e-9;
}
void CartesianReference::reset(const CartesianPose & pose)
{
  if (!valid_pose(pose)) {throw std::invalid_argument("invalid Cartesian pose");}
  start_ = target_ = reference_ = filtered_ = pose;
  start_.orientation.normalize();
  target_.orientation = reference_.orientation = filtered_.orientation = start_.orientation;
  elapsed_ = 0.0;
}
void CartesianReference::set_target(const CartesianPose & pose, const ServoJParameters & parameters)
{
  if (!valid_pose(pose)) {throw std::invalid_argument("invalid Cartesian target");}
  start_ = reference_;
  target_ = pose;
  target_.orientation.normalize();
  parameters_ = resolve_servoj_parameters(parameters, {});
  elapsed_ = 0.0;
}
CartesianPose CartesianReference::advance(double dt)
{
  if (dt <= 0.0) {return filtered_;}
  elapsed_ += dt;
  reference_ = blend(start_, target_, std::clamp(elapsed_ / parameters_.dt, 0.0, 1.0));
  const double tau = std::max(parameters_.lookahead_time * 300.0 / parameters_.gain, 1e-4);
  filtered_ = blend(filtered_, reference_, -std::expm1(-dt / tau));
  return filtered_;
}

struct CartesianControl::Impl
{
  CartesianImpedanceController controller;
  pinocchio::Data data;
  IKOptions options;
  JointVector lower, upper;
  CartesianReference reference;
  CartesianPose current;
  std::string error;
  Eigen::Vector3d shoulder, tool_offset;
  Eigen::Matrix3d home_rotation;
  double upper_length, forearm_length;
  pinocchio::JointIndex elbow_id, wrist_id;
  bool initialized{false};

  Impl(const std::string & urdf, const std::string & frame, const ImpedanceGains & gains,
    const IKOptions & ik, const JointVector & lo, const JointVector & hi,
    const std::string & base_frame)
  : controller(urdf, frame, convert(gains)), data(controller.model()), options(ik), lower(lo), upper(hi)
  {
    if (!lo.allFinite() || !hi.allFinite() || (lo.array() >= hi.array()).any() ||
      ik.max_iterations < 1 || !std::isfinite(ik.timeout) || ik.timeout <= 0 ||
      !std::isfinite(ik.position_tolerance) || ik.position_tolerance <= 0 ||
      !std::isfinite(ik.orientation_tolerance) || ik.orientation_tolerance <= 0 ||
      !std::isfinite(ik.damping) || ik.damping <= 0)
    {
      throw std::invalid_argument("invalid Cartesian limits or IK options");
    }
    const auto & model = controller.model();
    for (int i = 0; i < 7; ++i) {
      const auto id = model.getJointId("gen3_joint_" + std::to_string(i + 1));
      if (id >= static_cast<pinocchio::JointIndex>(model.njoints) || model.joints[id].idx_v() != i) {
        throw std::invalid_argument("URDF must use Gen3 actuator order gen3_joint_1..7");
      }
    }
    elbow_id = model.getJointId("gen3_joint_4");
    wrist_id = model.getJointId("gen3_joint_6");
    const auto shoulder_id = model.getJointId("gen3_joint_2");
    const auto home = fk(JointVector::Zero());
    const auto base_id = model.getFrameId(base_frame);
    if (base_id >= static_cast<pinocchio::FrameIndex>(model.nframes) ||
      model.frames[base_id].parentJoint != 0 || !data.oMf[base_id].isIdentity(1e-8))
    {
      throw std::invalid_argument("base_frame must be a fixed frame at the URDF origin");
    }
    // The zero-pose Gen3 axes alternate -Z,+Y,-Z,+Y,-Z,+Y,-Z.
    // Project small transverse link offsets out ONLY for analytic seeds.
    // All final solutions use the exact URDF and its original rounded rotations.
    shoulder = Eigen::Vector3d(0, 0, data.oMi[shoulder_id].translation().z());
    upper_length = data.oMi[elbow_id].translation().z() - shoulder.z();
    forearm_length = data.oMi[wrist_id].translation().z() - data.oMi[elbow_id].translation().z();
    home_rotation = home.orientation.toRotationMatrix();
    tool_offset = home.position - data.oMi[wrist_id].translation();
    if (upper_length <= 0 || forearm_length <= 0) {
      throw std::invalid_argument("URDF does not match the Gen3 SRS seed geometry");
    }
  }
  CartesianPose fk(const JointVector & q)
  {
    if (!q.allFinite()) {throw std::invalid_argument("nonfinite joint angles");}
    pinocchio::forwardKinematics(controller.model(), data, controller.configurationFromJointAngles(q));
    pinocchio::updateFramePlacements(controller.model(), data);
    return from_se3(data.oMf[controller.controlFrameId()]);
  }
  bool fit(JointVector & q, const JointVector & seed) const
  {
    if (!q.allFinite()) {return false;}
    for (int i = 0; i < 7; ++i) {
      if (i % 2 == 0) {
        const double kmin = std::ceil((lower[i] - q[i]) / (2 * pi));
        const double kmax = std::floor((upper[i] - q[i]) / (2 * pi));
        if (kmin > kmax) {return false;}
        q[i] += 2 * pi * std::clamp(std::round((seed[i] - q[i]) / (2 * pi)), kmin, kmax);
      }
      if (q[i] < lower[i] - 1e-10 || q[i] > upper[i] + 1e-10) {return false;}
    }
    return true;
  }
  std::vector<JointVector> candidates(const CartesianPose & target, const JointVector & seed)
  {
    std::vector<JointVector> result;
    if (!valid_pose(target) || !seed.allFinite()) {return result;}
    fk(seed);
    const Eigen::Vector3d old_elbow = data.oMi[elbow_id].translation();
    const Eigen::Matrix3d desired_rotation = target.orientation.normalized().toRotationMatrix() * home_rotation.transpose();
    const Eigen::Vector3d wrist = target.position - desired_rotation * tool_offset;
    const Eigen::Vector3d delta = wrist - shoulder;
    const double distance = delta.norm();
    if (distance < 1e-9 || distance > upper_length + forearm_length ||
      distance < std::abs(upper_length - forearm_length)) {return result;}
    const Eigen::Vector3d axis = delta / distance;
    const double along = (upper_length * upper_length - forearm_length * forearm_length + distance * distance) / (2 * distance);
    const double radius = std::sqrt(std::max(0.0, upper_length * upper_length - along * along));
    Eigen::Vector3d radial = old_elbow - shoulder;
    radial -= axis * radial.dot(axis);
    if (radial.norm() < 1e-8) {radial = axis.unitOrthogonal();}
    radial.normalize();
    const double elbow_angle = std::acos(std::clamp(
      (distance * distance - upper_length * upper_length - forearm_length * forearm_length) /
      (2 * upper_length * forearm_length), -1.0, 1.0));
    if (std::sin(elbow_angle) < 1e-8) {return result;}  // Numerical solver handles straight arms.
    for (double swivel : {0.0, pi / 2, -pi / 2, pi}) {
      const Eigen::Vector3d elbow = shoulder + axis * along +
        radius * (Eigen::AngleAxisd(swivel, axis) * radial);
      const Eigen::Vector3d z = (elbow - shoulder).normalized();
      const Eigen::Vector3d forearm = (wrist - elbow).normalized();
      for (double bend : {elbow_angle, -elbow_angle}) {
        Eigen::Vector3d x = (forearm - std::cos(bend) * z) / std::sin(bend);
        x = (x - x.dot(z) * z).normalized();
        Eigen::Matrix3d shoulder_rotation;
        shoulder_rotation.col(0) = x;
        shoulder_rotation.col(1) = z.cross(x);
        shoulder_rotation.col(2) = z;
        const Eigen::Matrix3d wrist_rotation =
          (shoulder_rotation * Eigen::AngleAxisd(bend, Eigen::Vector3d::UnitY()).toRotationMatrix()).transpose() * desired_rotation;
        for (const auto & s : zyz(shoulder_rotation, -seed[0])) {
          for (const auto & w : zyz(wrist_rotation, -seed[4])) {
            JointVector q;
            q << -s[0], s[1], -s[2], bend, -w[0], w[1], -w[2];
            if (fit(q, seed)) {result.push_back(q);}
          }
        }
      }
    }
    std::sort(result.begin(), result.end(), [&seed](const JointVector & a, const JointVector & b) {
      return (a - seed).squaredNorm() < (b - seed).squaredNorm();
    });
    return result;
  }
  bool refine(const CartesianPose & target, JointVector q, const JointVector & seed,
    JointVector & output, Clock::time_point deadline)
  {
    if (!fit(q, seed)) {return false;}
    for (int iteration = 0; iteration <= options.max_iterations; ++iteration) {
      if (Clock::now() >= deadline) {error = "IK time budget exceeded"; return false;}
      const auto pose = fk(q);
      Vector6 residual;
      residual.head<3>() = target.position - pose.position;
      residual.tail<3>() = pinocchio::log3(
        target.orientation.normalized().toRotationMatrix() * pose.orientation.toRotationMatrix().transpose());
      // Resolve below one streaming step. Accepting a 0.1 mm deadband at each
      // tick lets the Cartesian reference run ahead of the joint command and
      // can then deadlock velocity scaling even for a reachable slow motion.
      if (residual.head<3>().norm() <= std::min(options.position_tolerance, 1e-7) &&
        residual.tail<3>().norm() <= std::min(options.orientation_tolerance, 1e-6))
      {
        if (!fit(q, seed)) {return false;}
        output = q;
        error.clear();
        return true;
      }
      if (iteration == options.max_iterations) {break;}
      const auto configuration = controller.configurationFromJointAngles(q);
      pinocchio::computeJointJacobians(controller.model(), data, configuration);
      Matrix67 jacobian = Matrix67::Zero();
      pinocchio::getFrameJacobian(controller.model(), data, controller.controlFrameId(),
        pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
      Eigen::Matrix<double, 6, 6> matrix = jacobian * jacobian.transpose();
      matrix.diagonal().array() += options.damping * options.damping;
      JointVector step = jacobian.transpose() * matrix.ldlt().solve(residual);
      if (!step.allFinite()) {return false;}
      const double scale = std::min(1.0, 0.25 / std::max(1e-12, step.cwiseAbs().maxCoeff()));
      q += scale * step;
      // The final pose must still pass FK; clipping never makes a bad solution valid.
      q = q.cwiseMax(lower).cwiseMin(upper);
    }
    return false;
  }
  bool solve(const CartesianPose & target, const JointVector & seed, JointVector & output,
    Clock::time_point deadline)
  {
    error = "IK has no verified solution within limits";
    if (!valid_pose(target) || !seed.allFinite()) {error = "invalid IK input"; return false;}
    // Reserve part of the budget for geometric candidates after the local seed.
    const auto local_deadline = std::min(deadline, Clock::now() +
      std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(options.timeout * 0.45)));
    if (refine(target, seed, seed, output, local_deadline)) {return true;}
    if (Clock::now() >= deadline) {return false;}
    for (const auto & candidate : candidates(target, seed)) {
      if (Clock::now() >= deadline) {error = "IK time budget exceeded"; return false;}
      if (refine(target, candidate, seed, output, deadline)) {return true;}
    }
    return false;
  }
};

CartesianControl::CartesianControl(const std::string & urdf, const std::string & frame,
  const ImpedanceGains & gains, const IKOptions & ik, const JointVector & lower, const JointVector & upper,
  const std::string & base_frame)
: impl_(std::make_unique<Impl>(urdf, frame, gains, ik, lower, upper, base_frame)) {}
CartesianControl::~CartesianControl() = default;
CartesianPose CartesianControl::forward(const JointVector & q) {return impl_->fk(q);}
void CartesianControl::initialize(const JointVector & q)
{
  const auto pose = forward(q);
  impl_->controller.reset(q, to_se3(pose));
  impl_->current = pose;
  impl_->reference.reset(pose);
  impl_->initialized = true;
}
void CartesianControl::reset_reference(const JointVector & q) {impl_->reference.reset(forward(q));}
void CartesianControl::set_target(const CartesianPose & pose, const ServoJParameters & parameters)
{
  impl_->reference.set_target(pose, parameters);
}
JointVector CartesianControl::impedance(const JointVector & q, const JointVector & dq, double dt)
{
  if (!impl_->initialized) {throw std::logic_error("Cartesian controller is not initialized");}
  impl_->controller.setDesiredPose(to_se3(impl_->reference.advance(dt)));
  const auto torque = impl_->controller.computeTorque(q, dq);
  impl_->current = from_se3(impl_->controller.currentPose());
  if (!torque.allFinite()) {throw std::runtime_error("nonfinite impedance torque");}
  return torque;
}
bool CartesianControl::inverse(const CartesianPose & target, const JointVector & seed, JointVector & output)
{
  return impl_->solve(target, seed, output, Clock::now() +
    std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(impl_->options.timeout)));
}
std::vector<JointVector> CartesianControl::analytic_candidates(const CartesianPose & target, const JointVector & seed)
{
  return impl_->candidates(target, seed);
}
bool CartesianControl::position_step(double dt, const JointVector & previous,
  const JointVector & max_velocity, JointVector & output)
{
  output = previous;
  if (dt <= 0 || !max_velocity.allFinite() || (max_velocity.array() <= 0).any()) {return false;}
  const auto deadline = Clock::now() +
    std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(impl_->options.timeout));
  double scale = 1.0;
  for (int attempt = 0; attempt < 4; ++attempt) {
    auto trial = impl_->reference;
    const auto pose = trial.advance(dt * scale);
    JointVector q;
    if (!impl_->solve(pose, previous, q, deadline)) {return false;}
    const double ratio = ((q - previous).cwiseAbs().array() /
      (max_velocity.array() * dt)).maxCoeff();
    if (ratio <= 1.0 + 1e-8) {
      output = q;
      impl_->reference = trial;
      return true;
    }
    scale *= 0.9 / ratio;
  }
  impl_->error = "Cartesian progress held by joint velocity limits";
  return false;
}
CartesianPose CartesianControl::reference_pose() const {return impl_->reference.pose();}
CartesianPose CartesianControl::current_pose() const {return impl_->current;}
const std::string & CartesianControl::last_ik_error() const {return impl_->error;}
}  // namespace kortex_bringup
