#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "kortex_bringup/cartesian_control.hpp"
#include "kortex_bringup/cartesian_safety.hpp"
#include "kortex_bringup/msg/servo_l.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "kortex_bringup/hardware_client.hpp"
#include "kortex_bringup/joint_model.hpp"
#include "kortex_bringup/msg/robot_state.hpp"
#include "kortex_bringup/msg/send_torque.hpp"
#include "kortex_bringup/msg/servo_j.hpp"
#include "kortex_bringup/msg/speed_j.hpp"
#include "kortex_bringup/servoj.hpp"
#include "kortex_bringup/trajectory_sampler.hpp"

namespace kortex_bringup
{
namespace
{

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double duration_seconds(const builtin_interfaces::msg::Duration & duration)
{
  return static_cast<double>(duration.sec) + static_cast<double>(duration.nanosec) * 1e-9;
}

const char * mode_name(CommandMode mode)
{
  switch (mode) {
    case CommandMode::Velocity:
      return "velocity";
    case CommandMode::Torque:
      return "torque";
    case CommandMode::CartesianImpedance:
      return "cartesian_impedance";
    case CommandMode::Position:
    default:
      return "position";
  }
}

CommandMode parse_mode(const std::string & text)
{
  if (text == "position") {
    return CommandMode::Position;
  }
  if (text == "velocity") {
    return CommandMode::Velocity;
  }
  if (text == "cartesian_impedance") {
    return CommandMode::CartesianImpedance;
  }
  throw std::runtime_error("control_mode must be position, velocity or cartesian_impedance");
}

JointVector joint_vector(const std::vector<double> & values)
{
  if (values.size() != 7) {throw std::invalid_argument("Cartesian control requires 7 joints");}
  return Eigen::Map<const JointVector>(values.data());
}

bool within_tolerance(
  const std::vector<double> & actual,
  const std::vector<double> & desired,
  const std::vector<double> & tolerance)
{
  const std::size_t count = std::min(actual.size(), desired.size());
  for (std::size_t index = 0; index < count; ++index) {
    if (index < tolerance.size() && tolerance[index] > 0.0) {
      if (std::abs(actual[index] - desired[index]) > tolerance[index]) {
        return false;
      }
    }
  }
  return true;
}

class KortexDriver : public rclcpp::Node
{
public:
  KortexDriver()
  : rclcpp::Node("kortex_driver")
  {
    load_parameters();
    cartesian_ = std::make_unique<CartesianControl>(
      urdf_path_, control_frame_, impedance_gains_, ik_options_,
      joint_vector(lower_), joint_vector(upper_), base_frame_);
    create_interfaces();

    hardware_ = std::make_unique<HardwareClient>(
      robot_ip_, username_, password_, port_, port_realtime_);
    hardware_->connect();
    if (hardware_->actuator_count() != static_cast<int>(specs_.size())) {
      throw std::runtime_error("joint parameter count does not match the arm");
    }

    if (is_impedance() && clear_faults_on_startup_) {hardware_->clear_faults();}
    const CycleFeedback initial = hardware_->enter_low_level();
    if (is_impedance()) {validate_cartesian_feedback(initial);}
    initialize_state(initial);
    last_position_command_ = position_;
    cartesian_->initialize(joint_vector(position_));
    current_cartesian_pose_ = cartesian_->forward(joint_vector(position_));
    if (is_impedance()) {
      active_mode_ = requested_mode_ = CommandMode::CartesianImpedance;
      mode_atomic_.store(static_cast<int>(active_mode_));
      // Prime the torque fields while actuators still hold position. Continue
      // cyclic impedance commands throughout the sequential TCP mode changes,
      // so newly enabled torque actuators never wait with a zero command.
      try {
        const auto primed = hardware_->exchange(make_command(steady_seconds()));
        validate_cartesian_feedback(primed);
        apply_feedback(primed, 0.0, 0.0);
      } catch (...) {
        try {hardware_->emergency_stop();} catch (...) {}
        throw;
      }
    }

    running_ = true;
    cyclic_ = std::thread([this]() {cyclic_loop();});
    try {
      if (is_impedance()) {
        hardware_->set_control_mode(CommandMode::CartesianImpedance);
        if (fault_latched_.load()) {
          throw std::runtime_error("Impedance startup fault; restart required");
        }
      } else if (startup_mode_ == CommandMode::Velocity && !wait_for_mode(startup_mode_)) {
        throw std::runtime_error("timed out switching to the launch control mode");
      }
    } catch (...) {
      running_ = false;
      if (cyclic_.joinable()) {cyclic_.join();}
      if (switch_thread_.joinable()) {switch_thread_.join();}
      if (is_impedance()) {
        try {hardware_->emergency_stop();} catch (...) {}
      }
      throw;
    }
    RCLCPP_INFO(
      get_logger(), "Kortex low-level session open, %d actuators, launch mode %s",
      hardware_->actuator_count(), mode_name(startup_mode_));
  }

  ~KortexDriver() override
  {
    running_ = false;
    if (cyclic_.joinable()) {
      cyclic_.join();
    }
    if (switch_thread_.joinable()) {
      switch_thread_.join();
    }
    if (hardware_) {
      try {
        hardware_->exit_low_level();
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "failed to restore single-level servoing: %s", error.what());
      }
    }
  }

private:
  bool is_impedance() const {return startup_mode_ == CommandMode::CartesianImpedance;}

  struct StreamValues
  {
    std::vector<double> values;
    CartesianPose pose;
    bool cartesian{false};
    double dt{0.0};
    double lookahead_time{0.0};
    double gain{0.0};
    double stamp_sec{0.0};
    uint64_t sequence{0};
  };

  struct TrajectoryExecution
  {
    PreparedTrajectory trajectory;
    double start_sec{0.0};
    double goal_time_tolerance{0.0};
    std::vector<double> path_tolerance;
    std::vector<double> goal_tolerance;
    std::vector<double> command;
    std::vector<double> desired;
    bool active{false};
  };

  void load_parameters()
  {
    robot_ip_ = declare_parameter<std::string>("robot_ip", "192.168.1.10");
    username_ = declare_parameter<std::string>("username", "admin");
    password_ = declare_parameter<std::string>("password", "admin");
    port_ = static_cast<uint32_t>(declare_parameter<int>("port", 10000));
    port_realtime_ = static_cast<uint32_t>(declare_parameter<int>("port_realtime", 10001));
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    startup_only.description = "Selected at startup; restart the driver to change this parameter";
    startup_mode_ = parse_mode(declare_parameter<std::string>("control_mode", "position", startup_only));
    requested_mode_ = startup_mode_;
    const std::string prefix = declare_parameter<std::string>("joint_prefix", "");
    cycle_hz_ = declare_parameter<double>("cycle_hz", 1000.0);
    joint_state_rate_ = declare_parameter<double>("joint_state_publish_rate", 100.0);
    robot_state_rate_ = declare_parameter<double>("robot_state_publish_rate", 50.0);
    speedj_timeout_ = declare_parameter<double>("speedj_timeout", 0.1);
    torque_timeout_ = declare_parameter<double>("torque_timeout", 0.05);
    servoj_dt_ = declare_parameter<double>("servoj_dt", 0.03);
    servoj_lookahead_ = declare_parameter<double>("servoj_lookahead_time", 0.1);
    servoj_gain_ = declare_parameter<double>("servoj_gain", 300.0);
    default_goal_tolerance_ = declare_parameter<double>("default_goal_tolerance", 0.01);
    trajectory_action_name_ = declare_parameter<std::string>(
      "trajectory_action_name", "follow_joint_trajectory/follow_joint_trajectory");

    servol_defaults_.dt = declare_parameter<double>("servol_dt", 0.03, startup_only);
    servol_defaults_.lookahead_time = declare_parameter<double>("servol_lookahead_time", 0.1, startup_only);
    servol_defaults_.gain = declare_parameter<double>("servol_gain", 300.0, startup_only);
    urdf_path_ = declare_parameter<std::string>("urdf_path",
      ament_index_cpp::get_package_share_directory("kortex_bringup") + "/urdf/gen3_2f85.urdf", startup_only);
    base_frame_ = declare_parameter<std::string>("base_frame", "gen3_base_link", startup_only);
    control_frame_ = declare_parameter<std::string>("control_frame", "gen3_end_effector_link", startup_only);
    clear_faults_on_startup_ = declare_parameter<bool>("impedance_clear_faults_on_startup", true, startup_only);
    const auto stiffness = declare_parameter<std::vector<double>>("cartesian_stiffness",
      {500., 500., 500., 100., 100., 100.}, startup_only);
    const auto damping = declare_parameter<std::vector<double>>("cartesian_damping",
      {20., 20., 20., 4.472135955, 4.472135955, 4.472135955}, startup_only);
    if (stiffness.size() != 6 || damping.size() != 6) {
      throw std::invalid_argument("Cartesian stiffness/damping must have 6 entries");
    }
    std::copy(stiffness.begin(), stiffness.end(), impedance_gains_.stiffness.begin());
    std::copy(damping.begin(), damping.end(), impedance_gains_.damping.begin());
    impedance_gains_.nullspace_stiffness = declare_parameter<double>("nullspace_stiffness", 5., startup_only);
    impedance_gains_.nullspace_damping = declare_parameter<double>("nullspace_damping", 4.472135955, startup_only);
    impedance_gains_.pseudoinverse_damping = declare_parameter<double>("pseudoinverse_damping", 0.0001, startup_only);
    ik_options_.max_iterations = declare_parameter<int>("ik_max_iterations", 12, startup_only);
    ik_options_.timeout = declare_parameter<double>("ik_timeout", 0.0006, startup_only);
    ik_options_.position_tolerance = declare_parameter<double>("ik_position_tolerance", 0.0001, startup_only);
    ik_options_.orientation_tolerance = declare_parameter<double>("ik_orientation_tolerance", 0.001, startup_only);
    ik_options_.damping = declare_parameter<double>("ik_damping", 0.001, startup_only);

    // An empty brace initializer selects the ParameterDescriptor overload on Humble.
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names", std::vector<std::string>{});
    const auto lower = declare_parameter<std::vector<double>>(
      "lower_limits", std::vector<double>{});
    const auto upper = declare_parameter<std::vector<double>>(
      "upper_limits", std::vector<double>{});
    const auto max_velocity = declare_parameter<std::vector<double>>(
      "max_velocity", std::vector<double>{});
    const auto max_effort = declare_parameter<std::vector<double>>(
      "max_effort", std::vector<double>{});
    const auto unlimited = declare_parameter<std::vector<int64_t>>(
      "unlimited_rotation", std::vector<int64_t>{});
    const std::size_t count = joint_names_.size();
    if (count == 0 || lower.size() != count || upper.size() != count ||
      max_velocity.size() != count || max_effort.size() != count || unlimited.size() != count)
    {
      throw std::runtime_error("joint parameter arrays must be non-empty and the same length");
    }
    if (!std::isfinite(cycle_hz_) || cycle_hz_ < 1.0) {
      throw std::runtime_error("cycle_hz must be at least 1");
    }
    if (count != 7) {throw std::invalid_argument("this driver requires a Gen3 7-DoF arm");}
    specs_.resize(count);
    for (std::size_t index = 0; index < count; ++index) {
      if (!prefix.empty()) {
        joint_names_[index] = prefix + joint_names_[index];
      }
      if (!std::isfinite(lower[index]) || !std::isfinite(upper[index]) ||
        lower[index] >= upper[index] || !std::isfinite(max_velocity[index]) ||
        max_velocity[index] <= 0 || !std::isfinite(max_effort[index]) || max_effort[index] <= 0)
      {
        throw std::invalid_argument("joint limits, velocities and efforts must be finite and valid");
      }
      specs_[index].lower = lower[index];
      specs_[index].upper = upper[index];
      specs_[index].max_velocity = max_velocity[index];
      specs_[index].max_effort = max_effort[index];
      specs_[index].unlimited_rotation = unlimited[index] != 0;
    }
    lower_.resize(count);
    upper_.resize(count);
    max_velocity_.resize(count);
    max_effort_.resize(count);
    for (std::size_t index = 0; index < count; ++index) {
      lower_[index] = specs_[index].lower;
      upper_[index] = specs_[index].upper;
      max_velocity_[index] = specs_[index].max_velocity;
      max_effort_[index] = specs_[index].max_effort;
    }
  }

  void create_interfaces()
  {
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    robot_state_pub_ = create_publisher<msg::RobotState>("/robot_states", 10);
    const auto command_qos = rclcpp::SensorDataQoS();
    servoj_sub_ = create_subscription<msg::ServoJ>(
      "/servoj", command_qos,
      [this](const msg::ServoJ::SharedPtr message) {on_servoj(message);});
    servol_sub_ = create_subscription<msg::ServoL>(
      "/servol", command_qos,
      [this](const msg::ServoL::SharedPtr message) {on_servol(message);});
    current_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/current_pose", 10);
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/diagnostics", 10);
    diagnostics_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {publish_cartesian_state();});
    speedj_sub_ = create_subscription<msg::SpeedJ>(
      "/speedj", command_qos,
      [this](const msg::SpeedJ::SharedPtr message) {on_speedj(message);});
    if (!is_impedance()) {
      torque_sub_ = create_subscription<msg::SendTorque>(
        "/send_torque_rt", command_qos,
        [this](const msg::SendTorque::SharedPtr message) {on_torque(message);});
    }
    clear_error_srv_ = create_service<std_srvs::srv::Trigger>(
      "/clear_error",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {on_clear_error(response);});
    if (!is_impedance()) {
      enable_torque_srv_ = create_service<std_srvs::srv::SetBool>(
        "/enable_torque_receiver",
        [this](const std_srvs::srv::SetBool::Request::SharedPtr request,
          std_srvs::srv::SetBool::Response::SharedPtr response) {on_enable_torque(request, response);});
    } else {
      emergency_stop_srv_ = create_service<std_srvs::srv::Trigger>("~/emergency_stop",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
          estop_requested_.store(true);
          response->success = true;
          response->message = "Emergency stop requested; restart required to resume";
        });
    }
    action_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
      this, trajectory_action_name_,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJointTrajectory::Goal>) {
        if (is_impedance() || fault_latched_.load()) {return rclcpp_action::GoalResponse::REJECT;}
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>> goal) {
        handle_accepted(goal);
      });

    if (joint_state_rate_ > 0.0) {
      joint_state_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / joint_state_rate_),
        [this]() {publish_joint_state();});
    }
    if (robot_state_rate_ > 0.0) {
      robot_state_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / robot_state_rate_),
        [this]() {publish_robot_state();});
    }
  }

  void initialize_state(const CycleFeedback & feedback)
  {
    const std::size_t count = specs_.size();
    if (feedback.actuators.size() != count) {
      throw std::runtime_error("feedback actuator count does not match the joint list");
    }
    unwrap_.resize(count);
    position_.assign(count, 0.0);
    velocity_.assign(count, 0.0);
    effort_.assign(count, 0.0);
    at_limit_.assign(count, false);
    raw_deg_.assign(count, 0.0);
    for (std::size_t index = 0; index < count; ++index) {
      raw_deg_[index] = wrap_deg_0_360(feedback.actuators[index].position_deg);
      position_[index] = initialize_joint(specs_[index], raw_deg_[index]);
      unwrap_[index].position = position_[index];
      unwrap_[index].prev_raw_deg = raw_deg_[index];
      unwrap_[index].initialized = true;
      velocity_[index] = deg_to_rad(feedback.actuators[index].velocity_deg_s);
      effort_[index] = feedback.actuators[index].torque_nm;
      RCLCPP_INFO(
        get_logger(), "%s raw %.3f deg -> %.4f rad",
        joint_names_[index].c_str(), raw_deg_[index], position_[index]);
    }
    servoj_.reset(position_);
    trajectory_.command = position_;
    trajectory_.desired = position_;
    feedback_copy_ = feedback;
  }

  void on_servoj(const msg::ServoJ::SharedPtr message)
  {
    if ((!is_impedance() && mode_atomic_.load() != static_cast<int>(CommandMode::Position)) ||
      trajectory_active_.load() || fault_latched_.load()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "ignoring /servoj in this control mode, during a trajectory or after a fault");
      return;
    }
    if (message->position.size() != specs_.size()) {
      RCLCPP_WARN(get_logger(), "/servoj size %zu does not match %zu joints",
        message->position.size(), specs_.size());
      return;
    }
    for (std::size_t i = 0; i < message->position.size(); ++i) {
      if (!std::isfinite(message->position[i]) ||
        (is_impedance() && (message->position[i] < lower_[i] || message->position[i] > upper_[i])))
      {
        RCLCPP_WARN(get_logger(), "rejecting invalid ServoJ joint target");
        return;
      }
    }
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (trajectory_active_.load() || fault_latched_.load()) {return;}
    pending_servoj_.cartesian = false;
    pending_servoj_.values = message->position;
    pending_servoj_.dt = message->dt;
    pending_servoj_.lookahead_time = message->lookahead_time;
    pending_servoj_.gain = message->gain;
    pending_servoj_.stamp_sec = steady_seconds();
    ++pending_servoj_.sequence;
  }

  void on_servol(const msg::ServoL::SharedPtr message)
  {
    if ((!is_impedance() && mode_atomic_.load() != static_cast<int>(CommandMode::Position)) ||
      trajectory_active_.load() || fault_latched_.load())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "ignoring /servol in current state");
      return;
    }
    if (!message->header.frame_id.empty() && message->header.frame_id != base_frame_) {
      RCLCPP_WARN(get_logger(), "ServoL frame must be '%s'", base_frame_.c_str());
      return;
    }
    CartesianPose pose;
    pose.position = Eigen::Vector3d(message->pose.position.x, message->pose.position.y, message->pose.position.z);
    pose.orientation = Eigen::Quaterniond(message->pose.orientation.w, message->pose.orientation.x,
      message->pose.orientation.y, message->pose.orientation.z);
    if (!valid_pose(pose)) {RCLCPP_WARN(get_logger(), "rejecting invalid ServoL pose"); return;}
    pose.orientation.normalize();
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (trajectory_active_.load() || fault_latched_.load()) {return;}
    pending_servoj_.cartesian = true;
    pending_servoj_.pose = pose;
    pending_servoj_.dt = message->dt;
    pending_servoj_.lookahead_time = message->lookahead_time;
    pending_servoj_.gain = message->gain;
    pending_servoj_.stamp_sec = steady_seconds();
    ++pending_servoj_.sequence;
  }

  void on_speedj(const msg::SpeedJ::SharedPtr message)
  {
    if (mode_atomic_.load() != static_cast<int>(CommandMode::Velocity)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "ignoring /speedj outside velocity mode");
      return;
    }
    if (message->velocity.size() != specs_.size()) {
      RCLCPP_WARN(get_logger(), "/speedj size %zu does not match %zu joints",
        message->velocity.size(), specs_.size());
      return;
    }
    std::lock_guard<std::mutex> lock(command_mutex_);
    pending_speed_.values = message->velocity;
    pending_speed_.stamp_sec = steady_seconds();
    ++pending_speed_.sequence;
  }

  void on_torque(const msg::SendTorque::SharedPtr message)
  {
    if (mode_atomic_.load() != static_cast<int>(CommandMode::Torque)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "ignoring /send_torque_rt outside torque mode");
      return;
    }
    if (message->torque.size() != specs_.size()) {
      RCLCPP_WARN(get_logger(), "/send_torque_rt size %zu does not match %zu joints",
        message->torque.size(), specs_.size());
      return;
    }
    std::lock_guard<std::mutex> lock(command_mutex_);
    pending_torque_.values = message->torque;
    pending_torque_.stamp_sec = steady_seconds();
    ++pending_torque_.sequence;
  }

  void on_clear_error(const std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (is_impedance()) {
      response->success = false;
      response->message = "Restart impedance driver to clear faults and initialize at the current pose";
      return;
    }
    try {
      hardware_->clear_faults();
      reseed_.store(true);
      response->success = true;
      response->message = "faults cleared";
    } catch (const std::exception & error) {
      response->success = false;
      response->message = error.what();
    }
  }

  void on_enable_torque(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response)
  {
    if (is_impedance()) {
      response->success = false;
      response->message = "Impedance mode is fixed at startup";
      return;
    }
    const CommandMode mode = request->data ? CommandMode::Torque : startup_mode_;
    const bool applied = wait_for_mode(mode);
    response->success = applied;
    response->message = applied ?
      std::string("control mode is now ") + mode_name(mode) :
      std::string("timed out waiting for the control mode switch");
  }

  bool wait_for_mode(CommandMode mode)
  {
    if (is_impedance() || mode == CommandMode::CartesianImpedance) {return false;}
    {
      std::lock_guard<std::mutex> lock(mode_mutex_);
      requested_mode_ = mode;
      switch_failed_ = false;
      if (active_mode_ == mode && !switch_running_.load()) {
        mode_atomic_.store(static_cast<int>(active_mode_));
        return true;
      }
    }
    std::unique_lock<std::mutex> lock(mode_mutex_);
    return mode_cv_.wait_for(lock, std::chrono::seconds(3), [this, mode]() {
      return active_mode_ == mode && !switch_running_.load();
    });
  }

  void handle_accepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>> goal_handle)
  {
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    if (mode_atomic_.load() != static_cast<int>(CommandMode::Position)) {
      result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
      result->error_string = "FollowJointTrajectory requires position mode";
      goal_handle->abort(result);
      return;
    }

    const auto goal = goal_handle->get_goal();
    std::vector<int> order;
    std::string error;
    if (!joint_order(goal->trajectory.joint_names, order, error)) {
      result->error_code = FollowJointTrajectory::Result::INVALID_JOINTS;
      result->error_string = error;
      goal_handle->abort(result);
      return;
    }

    std::vector<TrajectoryPoint> points;
    points.reserve(goal->trajectory.points.size());
    for (const auto & point : goal->trajectory.points) {
      TrajectoryPoint converted;
      converted.time_from_start = duration_seconds(point.time_from_start);
      converted.positions.assign(specs_.size(), 0.0);
      if (!point.velocities.empty()) {
        converted.velocities.assign(specs_.size(), 0.0);
      }
      if (point.positions.size() != order.size() ||
        (!point.velocities.empty() && point.velocities.size() != order.size()))
      {
        result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
        result->error_string = "trajectory point size does not match joint_names";
        goal_handle->abort(result);
        return;
      }
      for (std::size_t index = 0; index < order.size(); ++index) {
        converted.positions[static_cast<std::size_t>(order[index])] = point.positions[index];
        if (!point.velocities.empty()) {
          converted.velocities[static_cast<std::size_t>(order[index])] = point.velocities[index];
        }
      }
      points.push_back(std::move(converted));
    }

    const PreparedTrajectory prepared = prepare_trajectory(points, specs_.size(), lower_, upper_);
    if (prepared.check != TrajectoryCheck::Ok) {
      result->error_code = prepared.check == TrajectoryCheck::PositionOutOfRange ?
        FollowJointTrajectory::Result::INVALID_GOAL :
        FollowJointTrajectory::Result::INVALID_GOAL;
      result->error_string = std::string(trajectory_check_name(prepared.check)) + ": " + prepared.detail;
      goal_handle->abort(result);
      return;
    }

    std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>> previous;
    {
      std::lock_guard<std::mutex> lock(trajectory_mutex_);
      if (active_goal_ && active_goal_->is_active()) {
        previous = active_goal_;
      }
      trajectory_.trajectory = prepared;
      trajectory_.start_sec = steady_seconds();
      trajectory_.goal_time_tolerance = duration_seconds(goal->goal_time_tolerance);
      trajectory_.path_tolerance.assign(specs_.size(), -1.0);
      trajectory_.goal_tolerance.assign(specs_.size(), default_goal_tolerance_);
      fill_tolerance(goal->path_tolerance, trajectory_.path_tolerance, false);
      fill_tolerance(goal->goal_tolerance, trajectory_.goal_tolerance, true);
      trajectory_.command = position_snapshot();
      trajectory_.desired = trajectory_.command;
      trajectory_.active = true;
      active_goal_ = goal_handle;
      trajectory_active_.store(true);
    }
    if (previous) {
      auto preempted = std::make_shared<FollowJointTrajectory::Result>();
      preempted->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
      preempted->error_string = "preempted by a new goal";
      previous->abort(preempted);
    }
  }

  bool joint_order(
    const std::vector<std::string> & names,
    std::vector<int> & order,
    std::string & error) const
  {
    if (names.size() != joint_names_.size()) {
      error = "trajectory joint_names must list every arm joint";
      return false;
    }
    order.assign(names.size(), -1);
    std::vector<char> seen(joint_names_.size(), 0);
    for (std::size_t index = 0; index < names.size(); ++index) {
      const auto found = std::find(joint_names_.begin(), joint_names_.end(), names[index]);
      if (found == joint_names_.end()) {
        error = "unknown joint " + names[index];
        return false;
      }
      const auto slot = static_cast<std::size_t>(std::distance(joint_names_.begin(), found));
      if (seen[slot]) {
        error = "duplicate joint " + names[index];
        return false;
      }
      seen[slot] = 1;
      order[index] = static_cast<int>(slot);
    }
    return true;
  }

  void fill_tolerance(
    const std::vector<control_msgs::msg::JointTolerance> & tolerances,
    std::vector<double> & output,
    bool keep_default) const
  {
    if (tolerances.empty() && keep_default) {
      return;
    }
    for (const auto & tolerance : tolerances) {
      const auto found = std::find(joint_names_.begin(), joint_names_.end(), tolerance.name);
      if (found == joint_names_.end()) {
        continue;
      }
      const auto slot = static_cast<std::size_t>(std::distance(joint_names_.begin(), found));
      output[slot] = tolerance.position;
    }
  }

  std::vector<double> position_snapshot() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return position_;
  }

  void cyclic_loop()
  {
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / cycle_hz_));
    auto scheduled = std::chrono::steady_clock::now();
    auto previous = scheduled;
    while (running_.load()) {
      const auto wake = std::chrono::steady_clock::now();
      const double jitter_ms = std::chrono::duration<double, std::milli>(wake - scheduled).count();
      const double period_ms = std::chrono::duration<double, std::milli>(wake - previous).count();
      previous = wake;
      if (is_impedance() && estop_requested_.load()) {
        latch_impedance_fault("Emergency stop requested through ROS service");
        break;
      }
      try {
        const CycleCommand command = make_command(steady_seconds());
        const CycleFeedback feedback = hardware_->exchange(command);
        if (is_impedance()) {
          // Retain the faulting raw sample for diagnostics without unwrapping
          // invalid angles or using it in the next torque computation.
          {
            std::lock_guard<std::mutex> lock(state_mutex_);
            feedback_copy_ = feedback;
          }
          validate_cartesian_feedback(feedback);
        }
        apply_feedback(feedback, period_ms, jitter_ms);
      } catch (const std::exception & error) {
        if (is_impedance()) {latch_impedance_fault(error.what()); break;}
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 1000, "cyclic exchange failed: %s", error.what());
      } catch (...) {
        if (is_impedance()) {latch_impedance_fault("Unknown cyclic exception"); break;}
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "unknown cyclic exception");
      }
      scheduled += period;
      const auto now = std::chrono::steady_clock::now();
      if (now > scheduled) {
        scheduled = now;
      } else {
        std::this_thread::sleep_until(scheduled);
      }
    }
  }

  void latch_impedance_fault(const std::string & reason)
  {
    fault_latched_.store(true);
    running_.store(false);
    std::string detail = reason;
    try {hardware_->emergency_stop();}
    catch (const std::exception & error) {detail += "; emergency stop RPC: " + std::string(error.what());}
    catch (...) {detail += "; unknown emergency stop RPC exception";}
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      cartesian_status_ = detail + "; restart required";
    }
    RCLCPP_ERROR(get_logger(), "Impedance fault latched: %s", detail.c_str());
  }

  CycleCommand make_command(double now_sec)
  {
    if (!is_impedance()) {poll_mode_switch();}
    const bool switching = switch_running_.load();
    CommandMode mode;
    {
      std::lock_guard<std::mutex> lock(mode_mutex_);
      mode = active_mode_;
    }
    if (mode_entered_.exchange(false)) {
      const std::vector<double> position = position_snapshot();
      servoj_.reset(position);
      cartesian_->reset_reference(joint_vector(position));
      cartesian_stream_active_ = false;
      last_position_command_ = position;
      {
        std::lock_guard<std::mutex> lock(command_mutex_);
        servoj_sequence_ = pending_servoj_.sequence;
        pending_speed_.values.clear();
        pending_torque_.values.clear();
        pending_speed_.sequence = 0;
        pending_torque_.sequence = 0;
        speed_sequence_ = 0;
        torque_sequence_ = 0;
      }
      if (mode != CommandMode::Position) {
        abort_active_goal(
          FollowJointTrajectory::Result::INVALID_GOAL, "control mode changed");
      }
    }
    if (reseed_.exchange(false)) {
      last_position_command_ = position_snapshot();
      servoj_.reset(last_position_command_);
      cartesian_->reset_reference(joint_vector(last_position_command_));
      cartesian_stream_active_ = false;
    }

    CycleCommand command;
    command.mode = mode;
    const std::size_t count = specs_.size();
    command.position_deg.assign(count, 0.0);
    command.velocity_deg_s.assign(count, 0.0);
    command.torque_nm.assign(count, 0.0);
    std::vector<double> raw_deg;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      raw_deg = raw_deg_;
    }
    for (std::size_t index = 0; index < count; ++index) {
      command.position_deg[index] = index < raw_deg.size() ? raw_deg[index] : 0.0;
    }

    if (switching) {
      return command;
    }

    if (mode == CommandMode::CartesianImpedance) {
      JointVector q, dq;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        q = joint_vector(position_);
        dq = joint_vector(velocity_);
      }
      accept_servoj(now_sec);
      const auto torque = cartesian_->impedance(q, dq, 1.0 / cycle_hz_);
      const auto limited = limit_cartesian_torque(torque, joint_vector(max_effort_));
      command.torque_nm.assign(limited.data(), limited.data() + 7);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        torque_saturated_ = (limited - torque).cwiseAbs().maxCoeff() > 1e-9;
      }
      return command;
    }

    if (mode == CommandMode::Position) {
      std::vector<double> position_command = last_position_command_;
      std::vector<bool> saturated(count, false);
      if (!advance_trajectory(now_sec, position_command)) {
        accept_servoj(now_sec);
        if (cartesian_stream_active_) {
          JointVector next;
          const bool solved = cartesian_->position_step(1.0 / cycle_hz_,
            joint_vector(last_position_command_), joint_vector(max_velocity_), next);
          position_command.assign(next.data(), next.data() + 7);
          std::lock_guard<std::mutex> lock(state_mutex_);
          cartesian_status_ = solved ? "" : cartesian_->last_ik_error();
          if (!solved) {++ik_hold_count_;}
        } else {
          servoj_.update(now_sec, 1.0 / cycle_hz_, max_velocity_, lower_, upper_, position_command, saturated);
        }
      } else {
        {
          std::lock_guard<std::mutex> lock(command_mutex_);
          servoj_sequence_ = pending_servoj_.sequence;
        }
        // A completed/cancelled action must not resume a stale Cartesian target.
        cartesian_stream_active_ = false;
        servoj_.reset(position_command);
      }
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        command_saturated_ = saturated;
        last_position_command_ = position_command;
      }
      for (std::size_t index = 0; index < count; ++index) {
        command.position_deg[index] = rad_to_wire_deg(position_command[index]);
      }
      return command;
    }

    if (mode == CommandMode::Velocity) {
      const std::vector<double> velocity = take_speed(now_sec);
      for (std::size_t index = 0; index < velocity.size() && index < count; ++index) {
        const double limited = std::clamp(
          velocity[index], -max_velocity_[index], max_velocity_[index]);
        command.velocity_deg_s[index] = rad_to_deg(limited);
      }
      return command;
    }

    const std::vector<double> torque = take_torque(now_sec);
    for (std::size_t index = 0; index < torque.size() && index < count; ++index) {
      command.torque_nm[index] = std::clamp(torque[index], -max_effort_[index], max_effort_[index]);
    }
    return command;
  }

  void poll_mode_switch()
  {
    // Join a finished switch before replacing the std::thread. Assigning over a
    // still-joinable thread calls std::terminate.
    if (switch_thread_.joinable()) {
      if (switch_running_.load()) {
        return;
      }
      switch_thread_.join();
    }
    CommandMode requested;
    CommandMode active;
    bool failed = false;
    {
      std::lock_guard<std::mutex> lock(mode_mutex_);
      requested = requested_mode_;
      active = active_mode_;
      failed = switch_failed_;
    }
    if (requested == active || failed) {
      return;
    }
    switch_running_.store(true);
    switch_thread_ = std::thread([this, requested]() {
      try {
        hardware_->set_control_mode(requested);
        {
          std::lock_guard<std::mutex> lock(mode_mutex_);
          active_mode_ = requested;
          switch_failed_ = false;
        }
        mode_atomic_.store(static_cast<int>(requested));
        mode_entered_.store(true);
        RCLCPP_INFO(get_logger(), "control mode is %s", mode_name(requested));
      } catch (const std::exception & error) {
        {
          std::lock_guard<std::mutex> lock(mode_mutex_);
          switch_failed_ = true;
        }
        RCLCPP_ERROR(get_logger(), "control mode switch failed: %s", error.what());
      }
      switch_running_.store(false);
      mode_cv_.notify_all();
    });
  }

  void accept_servoj(double now_sec)
  {
    StreamValues pending;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (pending_servoj_.sequence == servoj_sequence_) {
        return;
      }
      pending = pending_servoj_;
      servoj_sequence_ = pending_servoj_.sequence;
    }
    const auto defaults = pending.cartesian ? servol_defaults_ :
      ServoJParameters{servoj_dt_, servoj_lookahead_, servoj_gain_};
    const auto parameters = resolve_servoj_parameters(
      {pending.dt, pending.lookahead_time, pending.gain}, defaults);
    if (pending.cartesian || is_impedance()) {
      if (!cartesian_stream_active_ && !is_impedance()) {
        cartesian_->reset_reference(joint_vector(last_position_command_));
      }
      const auto pose = pending.cartesian ? pending.pose : cartesian_->forward(joint_vector(pending.values));
      cartesian_->set_target(pose, parameters);
      cartesian_stream_active_ = true;
    } else {
      if (cartesian_stream_active_) {servoj_.reset(last_position_command_);}
      cartesian_stream_active_ = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        cartesian_status_.clear();
      }
      servoj_.set_target(pending.values, now_sec, parameters.dt, parameters.lookahead_time, parameters.gain);
    }
  }

  std::vector<double> take_speed(double now_sec)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (pending_speed_.sequence != speed_sequence_) {
      speed_sequence_ = pending_speed_.sequence;
      speed_command_ = pending_speed_.values;
      speed_stamp_sec_ = pending_speed_.stamp_sec;
    }
    if (speed_command_.empty() || now_sec - speed_stamp_sec_ > speedj_timeout_) {
      return std::vector<double>(specs_.size(), 0.0);
    }
    return speed_command_;
  }

  std::vector<double> take_torque(double now_sec)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (pending_torque_.sequence != torque_sequence_) {
      torque_sequence_ = pending_torque_.sequence;
      torque_command_ = pending_torque_.values;
      torque_stamp_sec_ = pending_torque_.stamp_sec;
    }
    if (torque_command_.empty() || now_sec - torque_stamp_sec_ > torque_timeout_) {
      return std::vector<double>(specs_.size(), 0.0);
    }
    return torque_command_;
  }

  bool advance_trajectory(double now_sec, std::vector<double> & position_command)
  {
    std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>> goal;
    FollowJointTrajectory::Result::SharedPtr result;
    bool canceled = false;
    bool still_active = false;
    const std::vector<double> measured = position_snapshot();
    {
      std::lock_guard<std::mutex> lock(trajectory_mutex_);
      if (!trajectory_.active || !active_goal_) {
        trajectory_active_.store(false);
        return false;
      }
      goal = active_goal_;
      if (goal->is_canceling()) {
        trajectory_.active = false;
        trajectory_active_.store(false);
        canceled = true;
        result = std::make_shared<FollowJointTrajectory::Result>();
        result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
        result->error_string = "canceled";
        active_goal_.reset();
        position_command = trajectory_.command;
      } else {
        const double elapsed = now_sec - trajectory_.start_sec;
        std::vector<double> desired;
        std::vector<double> velocity;
        if (!sample_trajectory(trajectory_.trajectory, elapsed, desired, velocity)) {
          trajectory_.active = false;
          trajectory_active_.store(false);
          result = std::make_shared<FollowJointTrajectory::Result>();
          result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
          result->error_string = "failed to sample trajectory";
          active_goal_.reset();
        } else {
          trajectory_.desired = desired;
          const double cycle_dt = 1.0 / cycle_hz_;
          if (trajectory_.command.size() != desired.size()) {
            trajectory_.command = measured;
          }
          for (std::size_t index = 0; index < desired.size(); ++index) {
            const double step = max_velocity_[index] * cycle_dt;
            double next = std::clamp(
              desired[index], trajectory_.command[index] - step, trajectory_.command[index] + step);
            next = std::clamp(next, lower_[index], upper_[index]);
            trajectory_.command[index] = next;
          }
          position_command = trajectory_.command;
          const double duration = trajectory_.trajectory.times.back();
          if (!within_tolerance(measured, desired, trajectory_.path_tolerance)) {
            trajectory_.active = false;
            trajectory_active_.store(false);
            result = std::make_shared<FollowJointTrajectory::Result>();
            result->error_code = FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED;
            result->error_string = "path tolerance violated";
            active_goal_.reset();
          } else if (elapsed >= duration) {
            if (within_tolerance(measured, desired, trajectory_.goal_tolerance)) {
              trajectory_.active = false;
              trajectory_active_.store(false);
              result = std::make_shared<FollowJointTrajectory::Result>();
              result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
              result->error_string = "successful";
              active_goal_.reset();
              servoj_.reset(trajectory_.command);
            } else if (elapsed > duration + trajectory_.goal_time_tolerance) {
              trajectory_.active = false;
              trajectory_active_.store(false);
              result = std::make_shared<FollowJointTrajectory::Result>();
              result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
              result->error_string = "goal tolerance violated";
              active_goal_.reset();
            }
          }
          still_active = trajectory_.active;
        }
      }
    }
    if (canceled && goal) {
      goal->canceled(result);
    } else if (result && goal && goal->is_active()) {
      if (result->error_code == FollowJointTrajectory::Result::SUCCESSFUL) {
        goal->succeed(result);
      } else {
        goal->abort(result);
      }
    }
    return canceled || result || still_active;
  }

  void abort_active_goal(int32_t code, const std::string & message)
  {
    std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>> goal;
    {
      std::lock_guard<std::mutex> lock(trajectory_mutex_);
      if (!active_goal_) {
        trajectory_.active = false;
        trajectory_active_.store(false);
        return;
      }
      goal = active_goal_;
      active_goal_.reset();
      trajectory_.active = false;
      trajectory_active_.store(false);
    }
    if (goal && goal->is_active()) {
      auto result = std::make_shared<FollowJointTrajectory::Result>();
      result->error_code = code;
      result->error_string = message;
      goal->abort(result);
    }
  }

  void publish_trajectory_feedback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>> & goal)
  {
    std::vector<double> desired;
    std::vector<double> actual;
    {
      std::lock_guard<std::mutex> lock(trajectory_mutex_);
      desired = trajectory_.desired;
    }
    actual = position_snapshot();
    auto feedback = std::make_shared<FollowJointTrajectory::Feedback>();
    feedback->joint_names = joint_names_;
    feedback->desired.positions = desired;
    feedback->actual.positions = actual;
    feedback->error.positions.resize(actual.size());
    for (std::size_t index = 0; index < actual.size() && index < desired.size(); ++index) {
      feedback->error.positions[index] = actual[index] - desired[index];
    }
    goal->publish_feedback(feedback);
  }

  void apply_feedback(const CycleFeedback & feedback, double period_ms, double jitter_ms)
  {
    if (feedback.actuators.size() != specs_.size()) {
      return;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    feedback_copy_ = feedback;
    cycle_period_ms_ = period_ms;
    cycle_jitter_ms_ = jitter_ms;
    for (std::size_t index = 0; index < specs_.size(); ++index) {
      raw_deg_[index] = wrap_deg_0_360(feedback.actuators[index].position_deg);
      update_joint(unwrap_[index], raw_deg_[index]);
      position_[index] = unwrap_[index].position;
      velocity_[index] = deg_to_rad(feedback.actuators[index].velocity_deg_s);
      effort_[index] = feedback.actuators[index].torque_nm;
      const bool outside =
        position_[index] < lower_[index] - 1e-4 || position_[index] > upper_[index] + 1e-4;
      const bool saturated = index < command_saturated_.size() && command_saturated_[index];
      at_limit_[index] = outside || saturated;
    }
    if (++pose_cycle_count_ >= std::max(1, static_cast<int>(cycle_hz_ / 50.0))) {
      pose_cycle_count_ = 0;
      current_cartesian_pose_ = cartesian_->forward(joint_vector(position_));
    }
  }

  void publish_joint_state()
  {
    sensor_msgs::msg::JointState message;
    message.header.stamp = now();
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      message.name = joint_names_;
      message.position = position_;
      message.velocity = velocity_;
      message.effort = effort_;
    }
    joint_state_pub_->publish(message);
    publish_active_feedback();
  }

  void publish_active_feedback()
  {
    std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>> goal;
    {
      std::lock_guard<std::mutex> lock(trajectory_mutex_);
      if (!trajectory_.active) {
        return;
      }
      goal = active_goal_;
    }
    if (goal && goal->is_active()) {
      publish_trajectory_feedback(goal);
    }
  }

  void publish_robot_state()
  {
    msg::RobotState message;
    CommandMode mode;
    {
      std::lock_guard<std::mutex> lock(mode_mutex_);
      mode = active_mode_;
    }
    message.control_mode = mode_name(mode);
    message.torque_receiver_enabled = mode == CommandMode::Torque;
    std::lock_guard<std::mutex> lock(state_mutex_);
    const std::size_t count = feedback_copy_.actuators.size();
    message.fault_bank_a.resize(count);
    message.fault_bank_b.resize(count);
    message.warning_bank_a.resize(count);
    message.warning_bank_b.resize(count);
    message.temperature_motor.resize(count);
    message.temperature_core.resize(count);
    for (std::size_t index = 0; index < count; ++index) {
      const ActuatorSample & sample = feedback_copy_.actuators[index];
      message.fault_bank_a[index] = sample.fault_a;
      message.fault_bank_b[index] = sample.fault_b;
      message.warning_bank_a[index] = sample.warning_a;
      message.warning_bank_b[index] = sample.warning_b;
      message.temperature_motor[index] = sample.temperature_motor;
      message.temperature_core[index] = sample.temperature_core;
    }
    message.position = raw_deg_;
    message.velocity = velocity_;
    message.torque = effort_;
    message.tool_pose_x = feedback_copy_.tool_pose_x;
    message.tool_pose_y = feedback_copy_.tool_pose_y;
    message.tool_pose_z = feedback_copy_.tool_pose_z;
    message.tool_pose_theta_x = feedback_copy_.tool_pose_theta_x;
    message.tool_pose_theta_y = feedback_copy_.tool_pose_theta_y;
    message.tool_pose_theta_z = feedback_copy_.tool_pose_theta_z;
    message.frame_id = feedback_copy_.frame_id;
    message.cycle_period_ms = cycle_period_ms_;
    message.cycle_jitter_ms = cycle_jitter_ms_;
    message.at_virtual_limit = at_limit_;
    robot_state_pub_->publish(message);
  }

  void publish_cartesian_state()
  {
    geometry_msgs::msg::PoseStamped pose;
    diagnostic_msgs::msg::DiagnosticArray diagnostics;
    pose.header.stamp = now();
    pose.header.frame_id = base_frame_;
    diagnostics.header = pose.header;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "kortex_driver/cartesian_control";
    status.hardware_id = robot_ip_;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      pose.pose.position.x = current_cartesian_pose_.position.x();
      pose.pose.position.y = current_cartesian_pose_.position.y();
      pose.pose.position.z = current_cartesian_pose_.position.z();
      pose.pose.orientation.x = current_cartesian_pose_.orientation.x();
      pose.pose.orientation.y = current_cartesian_pose_.orientation.y();
      pose.pose.orientation.z = current_cartesian_pose_.orientation.z();
      pose.pose.orientation.w = current_cartesian_pose_.orientation.w();
      status.level = fault_latched_.load() ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
        (!cartesian_status_.empty() || torque_saturated_ ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
        diagnostic_msgs::msg::DiagnosticStatus::OK);
      status.message = cartesian_status_.empty() ? "running" : cartesian_status_;
      const auto add = [&status](const std::string & key, const std::string & value) {
          diagnostic_msgs::msg::KeyValue item; item.key = key; item.value = value; status.values.push_back(item);
        };
      add("fault_latched", fault_latched_.load() ? "true" : "false");
      add("torque_saturated", torque_saturated_ ? "true" : "false");
      add("ik_hold_count", std::to_string(ik_hold_count_));
      add("cycle_period_ms", std::to_string(cycle_period_ms_));
      add("base_fault_a", std::to_string(feedback_copy_.base_fault_a));
      add("base_fault_b", std::to_string(feedback_copy_.base_fault_b));
    }
    current_pose_pub_->publish(pose);
    diagnostics.status.push_back(status);
    diagnostics_pub_->publish(diagnostics);
  }

  std::unique_ptr<CartesianControl> cartesian_;
  ServoJParameters servol_defaults_;
  ImpedanceGains impedance_gains_;
  IKOptions ik_options_;
  std::string urdf_path_, base_frame_, control_frame_;
  bool clear_faults_on_startup_{true};
  bool cartesian_stream_active_{false};
  std::vector<double> last_position_command_;
  std::atomic<bool> fault_latched_{false};
  std::atomic<bool> estop_requested_{false};
  CartesianPose current_cartesian_pose_;
  std::string cartesian_status_;
  uint64_t ik_hold_count_{0};
  int pose_cycle_count_{0};
  bool torque_saturated_{false};
  rclcpp::Subscription<msg::ServoL>::SharedPtr servol_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr emergency_stop_srv_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;

  std::string robot_ip_;
  std::string username_;
  std::string password_;
  uint32_t port_{10000};
  uint32_t port_realtime_{10001};
  CommandMode startup_mode_{CommandMode::Position};
  CommandMode active_mode_{CommandMode::Position};
  CommandMode requested_mode_{CommandMode::Position};
  bool switch_failed_{false};
  std::mutex mode_mutex_;
  std::condition_variable mode_cv_;
  std::atomic<bool> switch_running_{false};
  std::atomic<int> mode_atomic_{static_cast<int>(CommandMode::Position)};
  std::atomic<bool> mode_entered_{false};
  std::thread switch_thread_;

  double cycle_hz_{1000.0};
  double joint_state_rate_{100.0};
  double robot_state_rate_{50.0};
  double speedj_timeout_{0.1};
  double torque_timeout_{0.05};
  double servoj_dt_{0.03};
  double servoj_lookahead_{0.1};
  double servoj_gain_{300.0};
  double default_goal_tolerance_{0.01};
  std::string trajectory_action_name_;

  std::vector<std::string> joint_names_;
  std::vector<JointSpec> specs_;
  std::vector<double> lower_;
  std::vector<double> upper_;
  std::vector<double> max_velocity_;
  std::vector<double> max_effort_;
  std::vector<UnwrapState> unwrap_;
  std::vector<double> position_;
  std::vector<double> velocity_;
  std::vector<double> effort_;
  std::vector<double> raw_deg_;
  std::vector<bool> at_limit_;
  std::vector<bool> command_saturated_;
  CycleFeedback feedback_copy_;
  double cycle_period_ms_{0.0};
  double cycle_jitter_ms_{0.0};
  mutable std::mutex state_mutex_;

  ServoJController servoj_;
  StreamValues pending_servoj_;
  StreamValues pending_speed_;
  StreamValues pending_torque_;
  uint64_t servoj_sequence_{0};
  uint64_t speed_sequence_{0};
  uint64_t torque_sequence_{0};
  std::vector<double> speed_command_;
  std::vector<double> torque_command_;
  double speed_stamp_sec_{0.0};
  double torque_stamp_sec_{0.0};
  std::mutex command_mutex_;
  std::atomic<bool> reseed_{false};

  TrajectoryExecution trajectory_;
  std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJointTrajectory>> active_goal_;
  std::mutex trajectory_mutex_;
  std::atomic<bool> trajectory_active_{false};

  std::unique_ptr<HardwareClient> hardware_;
  std::thread cyclic_;
  std::atomic<bool> running_{false};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<msg::RobotState>::SharedPtr robot_state_pub_;
  rclcpp::Subscription<msg::ServoJ>::SharedPtr servoj_sub_;
  rclcpp::Subscription<msg::SpeedJ>::SharedPtr speedj_sub_;
  rclcpp::Subscription<msg::SendTorque>::SharedPtr torque_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_error_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_torque_srv_;
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr joint_state_timer_;
  rclcpp::TimerBase::SharedPtr robot_state_timer_;
};

}  // namespace
}  // namespace kortex_bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<kortex_bringup::KortexDriver>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("kortex_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
