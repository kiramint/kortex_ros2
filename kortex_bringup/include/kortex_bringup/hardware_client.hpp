#ifndef KORTEX_BRINGUP__HARDWARE_CLIENT_HPP_
#define KORTEX_BRINGUP__HARDWARE_CLIENT_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "kortex_bringup/controller.hpp"

namespace kortex_bringup
{

struct ActuatorSample
{
  double position_deg{0.0};
  double velocity_deg_s{0.0};
  double torque_nm{0.0};
  uint32_t fault_a{0};
  uint32_t fault_b{0};
  uint32_t warning_a{0};
  uint32_t warning_b{0};
  float temperature_motor{0.0f};
  float temperature_core{0.0f};
};

struct CycleFeedback
{
  uint32_t base_fault_a{0};
  uint32_t base_fault_b{0};
  std::vector<ActuatorSample> actuators;
  double tool_pose_x{0.0};
  double tool_pose_y{0.0};
  double tool_pose_z{0.0};
  double tool_pose_theta_x{0.0};
  double tool_pose_theta_y{0.0};
  double tool_pose_theta_z{0.0};
  uint32_t frame_id{0};
};

struct CycleCommand
{
  CommandMode mode{CommandMode::Position};
  // Unwrapped command, already converted to Kortex degrees in [0, 360).
  std::vector<double> position_deg;
  std::vector<double> velocity_deg_s;
  std::vector<double> torque_nm;
};

// TCP session on port 10000 and a second session on the UDP port 10001.
// exchange() is called only from the 1 kHz thread.
// set_control_mode(), clear_faults(), and exit_low_level() use the TCP router.
class HardwareClient
{
public:
  HardwareClient(
    std::string ip,
    std::string username,
    std::string password,
    uint32_t port,
    uint32_t port_realtime);
  ~HardwareClient();

  HardwareClient(const HardwareClient &) = delete;
  HardwareClient & operator=(const HardwareClient &) = delete;

  void connect();
  int actuator_count() const;

  // Switches the base to low-level servoing and sends one position frame.
  CycleFeedback enter_low_level();
  void set_control_mode(CommandMode mode);
  void clear_faults();
  void emergency_stop();
  void exit_low_level();

  CycleFeedback exchange(const CycleCommand & command);

  std::string last_router_error() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace kortex_bringup

#endif  // KORTEX_BRINGUP__HARDWARE_CLIENT_HPP_
