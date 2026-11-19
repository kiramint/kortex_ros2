#ifndef KORTEX_BRINGUP__JOINT_MODEL_HPP_
#define KORTEX_BRINGUP__JOINT_MODEL_HPP_

#include <cstddef>
#include <vector>

namespace kortex_bringup
{

struct JointSpec
{
  double lower{0.0};
  double upper{0.0};
  double max_velocity{1.0};
  double max_effort{1.0};
  // Infinite joints fold into (-pi, pi] at startup, then track out to [lower, upper].
  bool unlimited_rotation{false};
};

struct UnwrapState
{
  double position{0.0};
  double prev_raw_deg{0.0};
  bool initialized{false};
};

double deg_to_rad(double deg);
double rad_to_deg(double rad);

// Kortex wire position is degrees in [0, 360).
double wrap_deg_0_360(double deg);

// Map an unwrapped radian command onto the degree value Kortex expects.
double rad_to_wire_deg(double rad);

// First sample. Unlimited joints use the actuator zero and fold (180, 360) into
// negative angles, so startup lies in (-pi, pi]. Limited joints pick the
// 360-degree equivalent that sits inside [lower, upper].
double initialize_joint(const JointSpec & spec, double raw_deg);

// Integrate a new wrapped Kortex sample into the unwrapped radian position.
void update_joint(UnwrapState & state, double raw_deg);

double clamp_position(const JointSpec & spec, double position, bool * saturated = nullptr);

}  // namespace kortex_bringup

#endif  // KORTEX_BRINGUP__JOINT_MODEL_HPP_
