#include "kortex_bringup/hardware_client.hpp"

#include <mutex>
#include <stdexcept>
#include <utility>

#include "ActuatorConfig.pb.h"
#include "ActuatorConfigClientRpc.h"
#include "Base.pb.h"
#include "BaseClientRpc.h"
#include "BaseCyclicClientRpc.h"
#include "KDetailedException.h"
#include "RouterClient.h"
#include "Session.pb.h"
#include "SessionManager.h"
#include "TransportClientTcp.h"
#include "TransportClientUdp.h"

namespace kortex_bringup
{
namespace
{

std::string current_exception_text()
{
  try {
    throw;
  } catch (const Kinova::Api::KDetailedException & error) {
    return error.what();
  } catch (const std::exception & error) {
    return error.what();
  } catch (...) {
    return "unknown Kortex error";
  }
}

Kinova::Api::ActuatorConfig::ControlMode to_kortex_mode(CommandMode mode)
{
  using Mode = Kinova::Api::ActuatorConfig::ControlMode;
  switch (mode) {
    case CommandMode::Velocity:
      return Mode::VELOCITY;
    case CommandMode::Torque:
    case CommandMode::CartesianImpedance:
      return Mode::TORQUE;
    case CommandMode::Position:
    default:
      return Mode::POSITION;
  }
}

CycleFeedback from_feedback(const Kinova::Api::BaseCyclic::Feedback & feedback)
{
  CycleFeedback out;
  out.frame_id = feedback.frame_id();
  if (feedback.has_base()) {
    const auto & base = feedback.base();
    out.base_fault_a = base.fault_bank_a();
    out.base_fault_b = base.fault_bank_b();
    out.tool_pose_x = base.tool_pose_x();
    out.tool_pose_y = base.tool_pose_y();
    out.tool_pose_z = base.tool_pose_z();
    out.tool_pose_theta_x = base.tool_pose_theta_x();
    out.tool_pose_theta_y = base.tool_pose_theta_y();
    out.tool_pose_theta_z = base.tool_pose_theta_z();
  }
  out.actuators.resize(static_cast<std::size_t>(feedback.actuators_size()));
  for (int index = 0; index < feedback.actuators_size(); ++index) {
    const auto & actuator = feedback.actuators(index);
    ActuatorSample & sample = out.actuators[static_cast<std::size_t>(index)];
    sample.position_deg = actuator.position();
    sample.velocity_deg_s = actuator.velocity();
    sample.torque_nm = actuator.torque();
    sample.fault_a = actuator.fault_bank_a();
    sample.fault_b = actuator.fault_bank_b();
    sample.warning_a = actuator.warning_bank_a();
    sample.warning_b = actuator.warning_bank_b();
    sample.temperature_motor = actuator.temperature_motor();
    sample.temperature_core = actuator.temperature_core();
  }
  return out;
}

}  // namespace

struct HardwareClient::Impl
{
  std::string ip;
  std::string username;
  std::string password;
  uint32_t port{10000};
  uint32_t port_realtime{10001};
  bool low_level{false};
  int count{0};
  std::string last_error;
  mutable std::mutex error_mutex;
  std::mutex tcp_mutex;

  std::unique_ptr<Kinova::Api::TransportClientTcp> transport_tcp;
  std::unique_ptr<Kinova::Api::TransportClientUdp> transport_udp;
  std::unique_ptr<Kinova::Api::RouterClient> router_tcp;
  std::unique_ptr<Kinova::Api::RouterClient> router_udp;
  std::unique_ptr<Kinova::Api::SessionManager> session;
  std::unique_ptr<Kinova::Api::SessionManager> session_udp;
  std::unique_ptr<Kinova::Api::Base::BaseClient> base;
  std::unique_ptr<Kinova::Api::BaseCyclic::BaseCyclicClient> cyclic_tcp;
  std::unique_ptr<Kinova::Api::BaseCyclic::BaseCyclicClient> cyclic_udp;
  std::unique_ptr<Kinova::Api::ActuatorConfig::ActuatorConfigClient> actuator_config;

  Kinova::Api::BaseCyclic::Command command;
  Kinova::Api::RouterClientSendOptions cyclic_options{};
  CycleFeedback last_feedback;
  uint32_t frame_id{0};
};

HardwareClient::HardwareClient(
  std::string ip,
  std::string username,
  std::string password,
  uint32_t port,
  uint32_t port_realtime)
: impl_(std::make_unique<Impl>())
{
  impl_->ip = std::move(ip);
  impl_->username = std::move(username);
  impl_->password = std::move(password);
  impl_->port = port;
  impl_->port_realtime = port_realtime;
  impl_->cyclic_options.andForget = false;
  impl_->cyclic_options.delay_ms = 0;
  impl_->cyclic_options.timeout_ms = 20;
}

HardwareClient::~HardwareClient()
{
  try {
    exit_low_level();
  } catch (...) {
  }
  if (!impl_) {
    return;
  }
  try {
    if (impl_->session_udp) {
      impl_->session_udp->CloseSession();
    }
  } catch (...) {
  }
  try {
    if (impl_->session) {
      impl_->session->CloseSession();
    }
  } catch (...) {
  }
  impl_->session_udp.reset();
  impl_->session.reset();
  impl_->base.reset();
  impl_->cyclic_tcp.reset();
  impl_->cyclic_udp.reset();
  impl_->actuator_config.reset();
  if (impl_->router_tcp) {
    impl_->router_tcp->SetActivationStatus(false);
  }
  if (impl_->router_udp) {
    impl_->router_udp->SetActivationStatus(false);
  }
  if (impl_->transport_tcp) {
    impl_->transport_tcp->disconnect();
  }
  if (impl_->transport_udp) {
    impl_->transport_udp->disconnect();
  }
  impl_->router_tcp.reset();
  impl_->router_udp.reset();
}

void HardwareClient::connect()
{
  auto on_error = [impl = impl_.get()](Kinova::Api::KError error) {
      std::lock_guard<std::mutex> lock(impl->error_mutex);
      impl->last_error = error.toString();
    };
  try {
    impl_->transport_tcp = std::make_unique<Kinova::Api::TransportClientTcp>();
    impl_->transport_udp = std::make_unique<Kinova::Api::TransportClientUdp>();
    if (!impl_->transport_tcp->connect(impl_->ip, impl_->port)) {
      throw std::runtime_error("TCP connect failed");
    }
    if (!impl_->transport_udp->connect(impl_->ip, impl_->port_realtime)) {
      throw std::runtime_error("UDP connect failed");
    }
    impl_->router_tcp = std::make_unique<Kinova::Api::RouterClient>(
      impl_->transport_tcp.get(), on_error);
    impl_->router_udp = std::make_unique<Kinova::Api::RouterClient>(
      impl_->transport_udp.get(), on_error);

    auto info = Kinova::Api::Session::CreateSessionInfo();
    info.set_username(impl_->username);
    info.set_password(impl_->password);
    info.set_session_inactivity_timeout(60000);
    info.set_connection_inactivity_timeout(2000);
    // BaseCyclic::Refresh on UDP is rejected unless that router has its own session.
    impl_->session = std::make_unique<Kinova::Api::SessionManager>(impl_->router_tcp.get());
    impl_->session->CreateSession(info);
    impl_->session_udp = std::make_unique<Kinova::Api::SessionManager>(impl_->router_udp.get());
    impl_->session_udp->CreateSession(info);

    impl_->base = std::make_unique<Kinova::Api::Base::BaseClient>(impl_->router_tcp.get());
    impl_->cyclic_tcp =
      std::make_unique<Kinova::Api::BaseCyclic::BaseCyclicClient>(impl_->router_tcp.get());
    impl_->cyclic_udp =
      std::make_unique<Kinova::Api::BaseCyclic::BaseCyclicClient>(impl_->router_udp.get());
    impl_->actuator_config =
      std::make_unique<Kinova::Api::ActuatorConfig::ActuatorConfigClient>(impl_->router_tcp.get());
    impl_->count = static_cast<int>(impl_->base->GetActuatorCount().count());
    if (impl_->count <= 0) {
      throw std::runtime_error("Kortex reported no actuators");
    }
  } catch (const std::runtime_error &) {
    throw;
  } catch (...) {
    throw std::runtime_error(current_exception_text());
  }
}

int HardwareClient::actuator_count() const
{
  return impl_->count;
}

CycleFeedback HardwareClient::enter_low_level()
{
  std::lock_guard<std::mutex> lock(impl_->tcp_mutex);
  try {
    auto servoing = Kinova::Api::Base::ServoingModeInformation();
    servoing.set_servoing_mode(Kinova::Api::Base::ServoingMode::LOW_LEVEL_SERVOING);
    impl_->base->SetServoingMode(servoing);
    impl_->low_level = true;

    impl_->last_feedback = from_feedback(impl_->cyclic_tcp->RefreshFeedback());
    CycleCommand hold;
    hold.mode = CommandMode::Position;
    hold.position_deg.resize(impl_->last_feedback.actuators.size());
    hold.velocity_deg_s.assign(hold.position_deg.size(), 0.0);
    hold.torque_nm.assign(hold.position_deg.size(), 0.0);
    for (std::size_t index = 0; index < hold.position_deg.size(); ++index) {
      hold.position_deg[index] = impl_->last_feedback.actuators[index].position_deg;
    }
    return exchange(hold);
  } catch (const std::runtime_error &) {
    throw;
  } catch (...) {
    throw std::runtime_error(current_exception_text());
  }
}

void HardwareClient::set_control_mode(CommandMode mode)
{
  std::lock_guard<std::mutex> lock(impl_->tcp_mutex);
  try {
    auto information = Kinova::Api::ActuatorConfig::ControlModeInformation();
    information.set_control_mode(to_kortex_mode(mode));
    for (int device_id = 1; device_id <= impl_->count; ++device_id) {
      impl_->actuator_config->SetControlMode(information, static_cast<uint32_t>(device_id));
    }
  } catch (const std::runtime_error &) {
    throw;
  } catch (...) {
    throw std::runtime_error(current_exception_text());
  }
}

void HardwareClient::clear_faults()
{
  std::lock_guard<std::mutex> lock(impl_->tcp_mutex);
  try {
    impl_->base->ClearFaults();
  } catch (const std::runtime_error &) {
    throw;
  } catch (...) {
    throw std::runtime_error(current_exception_text());
  }
}

void HardwareClient::emergency_stop()
{
  std::lock_guard<std::mutex> lock(impl_->tcp_mutex);
  try {
    impl_->base->ApplyEmergencyStop();
  } catch (...) {
    throw std::runtime_error(current_exception_text());
  }
}

void HardwareClient::exit_low_level()
{
  if (!impl_ || !impl_->low_level || !impl_->base) {
    return;
  }
  std::lock_guard<std::mutex> lock(impl_->tcp_mutex);
  impl_->low_level = false;
  try {
    auto information = Kinova::Api::ActuatorConfig::ControlModeInformation();
    information.set_control_mode(Kinova::Api::ActuatorConfig::ControlMode::POSITION);
    for (int device_id = 1; device_id <= impl_->count; ++device_id) {
      impl_->actuator_config->SetControlMode(information, static_cast<uint32_t>(device_id));
    }
  } catch (...) {
  }
  try {
    auto servoing = Kinova::Api::Base::ServoingModeInformation();
    servoing.set_servoing_mode(Kinova::Api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
    impl_->base->SetServoingMode(servoing);
  } catch (...) {
  }
}

CycleFeedback HardwareClient::exchange(const CycleCommand & command)
{
  try {
    const int count = impl_->count;
    while (impl_->command.actuators_size() < count) {
      impl_->command.add_actuators();
    }
    impl_->frame_id = impl_->frame_id >= 65535 ? 0 : impl_->frame_id + 1;
    impl_->command.set_frame_id(impl_->frame_id);

    for (int index = 0; index < count; ++index) {
      const std::size_t slot = static_cast<std::size_t>(index);
      auto * actuator = impl_->command.mutable_actuators(index);
      actuator->set_command_id(impl_->frame_id);

      double position_deg = 0.0;
      if (slot < command.position_deg.size()) {
        position_deg = command.position_deg[slot];
      } else if (slot < impl_->last_feedback.actuators.size()) {
        position_deg = impl_->last_feedback.actuators[slot].position_deg;
      }
      double velocity_deg_s = 0.0;
      if (slot < command.velocity_deg_s.size()) {
        velocity_deg_s = command.velocity_deg_s[slot];
      }
      double torque_nm = 0.0;
      if (slot < command.torque_nm.size()) {
        torque_nm = command.torque_nm[slot];
      }
      actuator->set_position(static_cast<float>(position_deg));
      actuator->set_velocity(static_cast<float>(velocity_deg_s));
      actuator->set_torque_joint(static_cast<float>(torque_nm));
      actuator->set_current_motor(0.0f);
    }

    const auto feedback = impl_->cyclic_udp->Refresh(impl_->command, 0, impl_->cyclic_options);
    impl_->last_feedback = from_feedback(feedback);
    return impl_->last_feedback;
  } catch (const std::runtime_error &) {
    throw;
  } catch (...) {
    throw std::runtime_error(current_exception_text());
  }
}

std::string HardwareClient::last_router_error() const
{
  std::lock_guard<std::mutex> lock(impl_->error_mutex);
  return impl_->last_error;
}

}  // namespace kortex_bringup
