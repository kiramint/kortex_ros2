#include <cmath>

#include "gtest/gtest.h"

#include "kortex_bringup/joint_model.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

kortex_bringup::JointSpec unlimited()
{
  kortex_bringup::JointSpec spec;
  spec.lower = -2.0 * kPi;
  spec.upper = 2.0 * kPi;
  spec.unlimited_rotation = true;
  return spec;
}

kortex_bringup::JointSpec limited(double lower, double upper)
{
  kortex_bringup::JointSpec spec;
  spec.lower = lower;
  spec.upper = upper;
  spec.unlimited_rotation = false;
  return spec;
}
}  // namespace

TEST(JointModel, UnlimitedStartupFoldsIntoPlusMinusPi)
{
  const auto spec = unlimited();
  EXPECT_NEAR(kortex_bringup::initialize_joint(spec, 122.297), 122.297 * kPi / 180.0, 1e-6);
  EXPECT_NEAR(kortex_bringup::initialize_joint(spec, 191.879), (191.879 - 360.0) * kPi / 180.0, 1e-6);
  EXPECT_NEAR(kortex_bringup::initialize_joint(spec, 350.0), -10.0 * kPi / 180.0, 1e-6);
  EXPECT_NEAR(kortex_bringup::initialize_joint(spec, 0.0), 0.0, 1e-9);
  EXPECT_NEAR(kortex_bringup::initialize_joint(spec, 180.0), kPi, 1e-9);
}

TEST(JointModel, LimitedStartupUsesTheReadingInsideTheMechanicalRange)
{
  const auto joint4 = limited(-2.57, 2.57);
  const double joint4_position = kortex_bringup::initialize_joint(joint4, 254.868);
  EXPECT_NEAR(joint4_position, (254.868 - 360.0) * kPi / 180.0, 1e-6);
  EXPECT_LT(joint4_position, 0.0);

  const auto joint6 = limited(-2.09, 2.09);
  EXPECT_NEAR(
    kortex_bringup::initialize_joint(joint6, 354.301),
    (354.301 - 360.0) * kPi / 180.0, 1e-6);
}

TEST(JointModel, UnwrapTracksMotionAcrossTheBranchCut)
{
  kortex_bringup::UnwrapState state;
  state.position = kortex_bringup::deg_to_rad(359.0);
  state.prev_raw_deg = 359.0;
  state.initialized = true;

  kortex_bringup::update_joint(state, 1.0);
  EXPECT_NEAR(state.position, kortex_bringup::deg_to_rad(361.0), 1e-9);

  kortex_bringup::update_joint(state, 359.0);
  EXPECT_NEAR(state.position, kortex_bringup::deg_to_rad(359.0), 1e-9);

  state.position = kortex_bringup::deg_to_rad(1.0);
  state.prev_raw_deg = 1.0;
  kortex_bringup::update_joint(state, 359.0);
  EXPECT_NEAR(state.position, kortex_bringup::deg_to_rad(-1.0), 1e-9);
}

TEST(JointModel, VirtualLimitClampsCommandsOnly)
{
  const auto spec = unlimited();
  bool saturated = false;
  EXPECT_NEAR(kortex_bringup::clamp_position(spec, 7.0, &saturated), 2.0 * kPi, 1e-9);
  EXPECT_TRUE(saturated);
  EXPECT_NEAR(kortex_bringup::clamp_position(spec, -7.0, &saturated), -2.0 * kPi, 1e-9);
  EXPECT_TRUE(saturated);
  EXPECT_NEAR(kortex_bringup::clamp_position(spec, 1.0, &saturated), 1.0, 1e-9);
  EXPECT_FALSE(saturated);

  EXPECT_DOUBLE_EQ(kortex_bringup::wrap_deg_0_360(-10.0), 350.0);
  EXPECT_DOUBLE_EQ(kortex_bringup::rad_to_wire_deg(kortex_bringup::deg_to_rad(370.0)), 10.0);
  EXPECT_NEAR(kortex_bringup::rad_to_wire_deg(kortex_bringup::deg_to_rad(-10.0)), 350.0, 1e-9);
}
