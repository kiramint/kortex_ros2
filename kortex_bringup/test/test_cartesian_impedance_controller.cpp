// Adapted from kortex_bringup_api (Apache-2.0); control equations preserved.
#include <cmath>
#include <string>

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>

#include "kortex_bringup/cartesian_impedance_controller.hpp"

namespace
{

using Controller = kortex_bringup::CartesianImpedanceController;

Controller::Gains defaultGains()
{
  Controller::Gains gains;
  gains.stiffness << 100.0, 100.0, 100.0, 5.0, 5.0, 5.0;
  gains.damping << 20.0, 20.0, 20.0, 4.472135955, 4.472135955, 4.472135955;
  return gains;
}

TEST(CartesianImpedanceController, BuildsSevenDofReducedModel)
{
  Controller controller(TEST_URDF_PATH, "gen3_end_effector_link", defaultGains());
  EXPECT_EQ(controller.model().nv, 7);
  EXPECT_LT(controller.controlFrameId(), controller.model().nframes);
}

TEST(CartesianImpedanceController, WrapsAnglesToMinusPiPi)
{
  constexpr double pi = 3.14159265358979323846;
  EXPECT_NEAR(Controller::wrapToPi(3.0 * pi), -pi, 1.0e-12);
  EXPECT_NEAR(Controller::wrapToPi(-3.0 * pi), pi, 1.0e-12);
  EXPECT_NEAR(Controller::wrapToPi(0.25), 0.25, 1.0e-12);
}

TEST(CartesianImpedanceController, EquilibriumCommandEqualsNonlinearCompensation)
{
  Controller controller(TEST_URDF_PATH, "gen3_end_effector_link", defaultGains());
  Controller::Vector7d q_angles = Controller::Vector7d::Zero();
  Controller::Vector7d dq = Controller::Vector7d::Zero();

  const pinocchio::SE3 pose = controller.computePose(q_angles);
  controller.reset(q_angles, pose);
  const Controller::Vector7d torque = controller.computeTorque(q_angles, dq);

  const Eigen::VectorXd q = controller.configurationFromJointAngles(q_angles);
  pinocchio::Data data(controller.model());
  const Eigen::VectorXd expected = pinocchio::nonLinearEffects(controller.model(), data, q, dq);
  EXPECT_TRUE(torque.isApprox(expected, 1.0e-9));
}

Controller::Vector7d nonlinearEffects(
  Controller & controller,
  const Controller::Vector7d & q_angles,
  const Controller::Vector7d & dq)
{
  const Eigen::VectorXd q = controller.configurationFromJointAngles(q_angles);
  pinocchio::Data data(controller.model());
  return pinocchio::nonLinearEffects(controller.model(), data, q, dq);
}

TEST(CartesianImpedanceController, TranslationalOffsetProducesTaskTorque)
{
  Controller controller(TEST_URDF_PATH, "gen3_end_effector_link", defaultGains());
  Controller::Vector7d q_angles = Controller::Vector7d::Zero();
  Controller::Vector7d dq = Controller::Vector7d::Zero();

  pinocchio::SE3 desired = controller.computePose(q_angles);
  desired.translation().x() += 0.01;
  controller.reset(q_angles, desired);
  const Controller::Vector7d torque = controller.computeTorque(q_angles, dq);
  const Controller::Vector7d task_torque = torque - nonlinearEffects(controller, q_angles, dq);

  EXPECT_TRUE(torque.allFinite());
  EXPECT_GT(task_torque.norm(), 1.0e-6);
}

TEST(CartesianImpedanceController, RotationalOffsetProducesTaskTorque)
{
  Controller controller(TEST_URDF_PATH, "gen3_end_effector_link", defaultGains());
  Controller::Vector7d q_angles = Controller::Vector7d::Zero();
  Controller::Vector7d dq = Controller::Vector7d::Zero();

  pinocchio::SE3 desired = controller.computePose(q_angles);
  desired.rotation() =
    Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix() * desired.rotation();
  controller.reset(q_angles, desired);
  const Controller::Vector7d torque = controller.computeTorque(q_angles, dq);
  const Controller::Vector7d task_torque = torque - nonlinearEffects(controller, q_angles, dq);

  EXPECT_TRUE(torque.allFinite());
  EXPECT_GT(task_torque.norm(), 1.0e-6);
}

}  // namespace
