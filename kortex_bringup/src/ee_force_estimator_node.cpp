#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>

#include "kortex_bringup/ee_force_estimator.hpp"

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxSamplePeriod = 0.2;

class EeForceEstimatorNode : public rclcpp::Node
{
public:
  EeForceEstimatorNode()
  : Node("ee_force_estimator")
  {
    const auto urdf_path = declare_parameter<std::string>("urdf_path", "");
    estimation_frame_ = declare_parameter<std::string>("estimation_frame", "tool_frame");
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names",
      std::vector<std::string>{
        "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_7"});
    cutoff_hz_ = declare_parameter<double>("velocity_filter_cutoff_hz", 5.0);
    const double jacobian_damping = declare_parameter<double>("jacobian_damping", 1.0e-4);

    if (urdf_path.empty()) {
      throw std::invalid_argument("urdf_path is required");
    }
    if (joint_names_.size() != kortex_bringup::EndEffectorForceEstimator::kArmDof) {
      throw std::invalid_argument("joint_names must contain exactly seven joints");
    }
    const std::unordered_set<std::string> unique_names(joint_names_.begin(), joint_names_.end());
    if (unique_names.size() != joint_names_.size() || unique_names.count("") != 0) {
      throw std::invalid_argument("joint_names must be seven non-empty unique names");
    }
    if (!std::isfinite(cutoff_hz_) || cutoff_hz_ <= 0.0) {
      throw std::invalid_argument("velocity_filter_cutoff_hz must be finite and positive");
    }

    estimator_ = std::make_unique<kortex_bringup::EndEffectorForceEstimator>(
      urdf_path, estimation_frame_, jacobian_damping);

    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>("/ee_wrench", 10);
    magnitude_pub_ = create_publisher<std_msgs::msg::Float64>("/ee_force_magnitude", 10);
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr message) {
        on_joint_state(message);
      });

    RCLCPP_INFO(
      get_logger(),
      "Estimating force in %s from %s with upright gravity (0, 0, -9.81)",
      estimation_frame_.c_str(), urdf_path.c_str());
  }

private:
  using Estimator = kortex_bringup::EndEffectorForceEstimator;

  bool extract(
    const sensor_msgs::msg::JointState & message,
    Estimator::Vector7d & position,
    Estimator::Vector7d & velocity,
    Estimator::Vector7d & effort) const
  {
    std::array<bool, Estimator::kArmDof> found{};
    for (std::size_t sample = 0; sample < message.name.size(); ++sample) {
      for (int joint = 0; joint < Estimator::kArmDof; ++joint) {
        if (message.name[sample] != joint_names_[static_cast<std::size_t>(joint)]) {
          continue;
        }
        if (found[static_cast<std::size_t>(joint)] ||
          sample >= message.position.size() ||
          sample >= message.velocity.size() ||
          sample >= message.effort.size())
        {
          return false;
        }
        found[static_cast<std::size_t>(joint)] = true;
        position(joint) = message.position[sample];
        velocity(joint) = message.velocity[sample];
        effort(joint) = message.effort[sample];
      }
    }
    for (const bool present : found) {
      if (!present) {
        return false;
      }
    }
    return true;
  }

  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    Estimator::Vector7d position;
    Estimator::Vector7d velocity;
    Estimator::Vector7d effort;
    if (!extract(*message, position, velocity, effort) ||
      !position.allFinite() || !velocity.allFinite() || !effort.allFinite())
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "joint state is missing a configured joint or has a non-finite value");
      return;
    }

    const rclcpp::Time stamp(message->header.stamp);
    if (!filter_ready_) {
      filtered_velocity_ = velocity;
      last_stamp_ = stamp;
      filter_ready_ = true;
      return;
    }

    const double dt = (stamp - last_stamp_).seconds();
    if (!std::isfinite(dt) || dt <= 0.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "joint state stamp did not advance");
      return;
    }
    if (dt > kMaxSamplePeriod) {
      filtered_velocity_ = velocity;
      last_stamp_ = stamp;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "joint state gap exceeded 0.2 s; reset velocity filter");
      return;
    }

    const double alpha = 1.0 - std::exp(-2.0 * kPi * cutoff_hz_ * dt);
    const Estimator::Vector7d previous = filtered_velocity_;
    filtered_velocity_ += alpha * (velocity - filtered_velocity_);
    const Estimator::Vector7d acceleration = (filtered_velocity_ - previous) / dt;
    last_stamp_ = stamp;

    const auto result = estimator_->estimate(
      position, filtered_velocity_, acceleration, effort);
    if (!result) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "force estimate failed");
      return;
    }

    geometry_msgs::msg::WrenchStamped wrench;
    wrench.header.stamp = message->header.stamp;
    wrench.header.frame_id = estimation_frame_;
    wrench.wrench.force.x = result->wrench(0);
    wrench.wrench.force.y = result->wrench(1);
    wrench.wrench.force.z = result->wrench(2);
    wrench.wrench.torque.x = result->wrench(3);
    wrench.wrench.torque.y = result->wrench(4);
    wrench.wrench.torque.z = result->wrench(5);
    wrench_pub_->publish(wrench);

    std_msgs::msg::Float64 magnitude;
    magnitude.data = result->force_magnitude;
    magnitude_pub_->publish(magnitude);
  }

  std::unique_ptr<Estimator> estimator_;
  std::vector<std::string> joint_names_;
  std::string estimation_frame_;
  double cutoff_hz_{5.0};
  Estimator::Vector7d filtered_velocity_{Estimator::Vector7d::Zero()};
  rclcpp::Time last_stamp_;
  bool filter_ready_{false};

  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr magnitude_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<EeForceEstimatorNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("ee_force_estimator"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
