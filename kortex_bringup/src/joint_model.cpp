#include "kortex_bringup/joint_model.hpp"

#include <algorithm>
#include <cmath>

namespace kortex_bringup
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
}  // namespace

double deg_to_rad(double deg)
{
  return deg * kDegToRad;
}

double rad_to_deg(double rad)
{
  return rad * kRadToDeg;
}

double wrap_deg_0_360(double deg)
{
  double wrapped = std::fmod(deg, 360.0);
  if (wrapped < 0.0) {
    wrapped += 360.0;
  }
  if (wrapped >= 360.0) {
    wrapped = 0.0;
  }
  return wrapped;
}

double rad_to_wire_deg(double rad)
{
  return wrap_deg_0_360(rad_to_deg(rad));
}

double initialize_joint(const JointSpec & spec, double raw_deg)
{
  const double raw = wrap_deg_0_360(raw_deg);
  const double raw_rad = deg_to_rad(raw);
  if (spec.unlimited_rotation) {
    double folded = raw_rad;
    if (folded > kPi) {
      folded -= kTwoPi;
    }
    return folded;
  }

  const double candidates[3] = {raw_rad, raw_rad - kTwoPi, raw_rad + kTwoPi};
  const double epsilon = 1e-3;
  for (const double candidate : candidates) {
    if (candidate >= spec.lower - epsilon && candidate <= spec.upper + epsilon) {
      return std::clamp(candidate, spec.lower, spec.upper);
    }
  }

  const double mid = 0.5 * (spec.lower + spec.upper);
  double closest = candidates[0];
  for (const double candidate : candidates) {
    if (std::abs(candidate - mid) < std::abs(closest - mid)) {
      closest = candidate;
    }
  }
  return std::clamp(closest, spec.lower, spec.upper);
}

void update_joint(UnwrapState & state, double raw_deg)
{
  const double raw = wrap_deg_0_360(raw_deg);
  if (!state.initialized) {
    state.prev_raw_deg = raw;
    state.initialized = true;
    return;
  }

  double delta_deg = raw - state.prev_raw_deg;
  if (delta_deg > 180.0) {
    delta_deg -= 360.0;
  } else if (delta_deg < -180.0) {
    delta_deg += 360.0;
  }
  state.position += deg_to_rad(delta_deg);
  state.prev_raw_deg = raw;
}

double clamp_position(const JointSpec & spec, double position, bool * saturated)
{
  const double clamped = std::clamp(position, spec.lower, spec.upper);
  if (saturated != nullptr) {
    *saturated = clamped != position;
  }
  return clamped;
}

}  // namespace kortex_bringup
