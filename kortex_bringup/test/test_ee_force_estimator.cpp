#include <cmath>
#include <limits>
#include <string>

#include <Eigen/SVD>
#include <gtest/gtest.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "kortex_bringup/arm_model.hpp"
#include "kortex_bringup/ee_force_estimator.hpp"

namespace
{

using Estimator = kortex_bringup::EndEffectorForceEstimator;

Estimator::Vector7d bentPose()
{
  Estimator::Vector7d pose;
  pose << 0.4, 0.7, 0.2, -1.3, 0.5, 1.1, -0.3;
  return pose;
}

struct SampleDynamics
{
  Estimator::Vector7d torque;
  Eigen::Matrix<double, 6, Estimator::kArmDof> jacobian;
};

SampleDynamics evaluate(
  const Estimator & estimator,
  const Estimator::Vector7d & joint_positions,
  const Estimator::Vector7d & joint_velocities,
  const Estimator::Vector7d & joint_accelerations)
{
  const pinocchio::Model & model = estimator.model();
  pinocchio::Data data(model);
  const Eigen::VectorXd q = pinocchio::integrate(
    model, pinocchio::neutral(model), joint_positions);
  const Eigen::VectorXd torque = pinocchio::rnea(
    model, data, q, joint_velocities, joint_accelerations);

  SampleDynamics sample;
  sample.torque = torque;
  pinocchio::computeJointJacobians(model, data, q);
  sample.jacobian.setZero();
  pinocchio::getFrameJacobian(
    model, data, estimator.frameId(), pinocchio::LOCAL, sample.jacobian);
  return sample;
}

double totalMass(const pinocchio::Model & model)
{
  double mass = 0.0;
  for (const auto & inertia : model.inertias) {
    mass += inertia.mass();
  }
  return mass;
}

}  // namespace

TEST(EndEffectorForceEstimator, BuildsSevenDofUprightModelFromUrdf)
{
  const Estimator estimator(TEST_URDF_PATH, "gen3_end_effector_link");
  const pinocchio::Model & model = estimator.model();

  ASSERT_EQ(model.nv, 7);
  ASSERT_EQ(model.njoints, 8);
  for (int index = 1; index <= 7; ++index) {
    EXPECT_EQ(
      model.names[static_cast<std::size_t>(index)], "gen3_joint_" + std::to_string(index));
  }

  const Eigen::Vector3d gravity = model.gravity.linear();
  EXPECT_NEAR(gravity.x(), 0.0, 1.0e-12);
  EXPECT_NEAR(gravity.y(), 0.0, 1.0e-12);
  EXPECT_NEAR(gravity.z(), -kortex_bringup::kUprightGravity, 1.0e-12);

  pinocchio::Model full_model;
  pinocchio::urdf::buildModel(TEST_URDF_PATH, full_model);
  EXPECT_NEAR(totalMass(model), totalMass(full_model), 1.0e-9);
  EXPECT_GT(totalMass(model), 5.0);
}

TEST(EndEffectorForceEstimator, StaticCompensationHasZeroExternalForce)
{
  Estimator estimator(TEST_URDF_PATH, "gen3_end_effector_link");
  const Estimator::Vector7d pose = bentPose();
  const Estimator::Vector7d zero = Estimator::Vector7d::Zero();
  const SampleDynamics dynamics = evaluate(estimator, pose, zero, zero);

  EXPECT_GT(dynamics.torque.norm(), 0.1);

  const auto estimated = estimator.estimate(pose, zero, zero, -dynamics.torque);
  ASSERT_TRUE(estimated.has_value());
  EXPECT_LT(estimated->wrench.norm(), 1.0e-6);
  EXPECT_LT(estimated->force_magnitude, 1.0e-6);
}

TEST(EndEffectorForceEstimator, DynamicCompensationHasZeroExternalForce)
{
  Estimator estimator(TEST_URDF_PATH, "gen3_end_effector_link");
  const Estimator::Vector7d pose = bentPose();
  Estimator::Vector7d velocity;
  Estimator::Vector7d acceleration;
  velocity << 0.2, -0.1, 0.15, 0.05, -0.2, 0.1, 0.25;
  acceleration << -0.3, 0.2, 0.1, -0.4, 0.05, 0.2, -0.1;
  const SampleDynamics dynamics = evaluate(estimator, pose, velocity, acceleration);

  const auto estimated = estimator.estimate(pose, velocity, acceleration, -dynamics.torque);
  ASSERT_TRUE(estimated.has_value());
  EXPECT_LT(estimated->wrench.norm(), 1.0e-6);
  EXPECT_LT(estimated->force_magnitude, 1.0e-6);
}

TEST(EndEffectorForceEstimator, RecoversKnownExternalWrench)
{
  Estimator estimator(TEST_URDF_PATH, "gen3_end_effector_link");
  const Estimator::Vector7d pose = bentPose();
  Estimator::Vector7d velocity;
  Estimator::Vector7d acceleration;
  velocity << 0.2, -0.1, 0.15, 0.05, -0.2, 0.1, 0.25;
  acceleration << -0.3, 0.2, 0.1, -0.4, 0.05, 0.2, -0.1;
  const SampleDynamics dynamics = evaluate(estimator, pose, velocity, acceleration);

  Eigen::JacobiSVD<Eigen::Matrix<double, 6, Estimator::kArmDof>> svd(dynamics.jacobian);
  ASSERT_GT(svd.singularValues().minCoeff(), 1.0e-2);

  Estimator::Vector6d wrench;
  wrench << 4.0, -2.5, 6.0, 0.3, -0.2, 0.1;
  const Estimator::Vector7d measured =
    -(dynamics.torque - dynamics.jacobian.transpose() * wrench);

  const auto estimated = estimator.estimate(pose, velocity, acceleration, measured);
  ASSERT_TRUE(estimated.has_value());
  EXPECT_NEAR(estimated->force_magnitude, wrench.head<3>().norm(), 1.0e-4);
  EXPECT_LT((estimated->wrench - wrench).norm(), 1.0e-3);
}

TEST(EndEffectorForceEstimator, RejectsNonFiniteSamples)
{
  Estimator estimator(TEST_URDF_PATH, "gen3_end_effector_link");
  const Estimator::Vector7d pose = bentPose();
  const Estimator::Vector7d zero = Estimator::Vector7d::Zero();

  Estimator::Vector7d infinite_position = pose;
  infinite_position(2) = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(estimator.estimate(infinite_position, zero, zero, zero).has_value());

  Estimator::Vector7d missing_torque = zero;
  missing_torque(0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(estimator.estimate(pose, zero, zero, missing_torque).has_value());
}

TEST(EndEffectorForceEstimator, BuildsGen3OnlyUrdf)
{
  const Estimator estimator(TEST_GEN3_ONLY_URDF_PATH, "tool_frame");
  const pinocchio::Model & model = estimator.model();

  ASSERT_EQ(model.nv, 7);
  ASSERT_EQ(model.njoints, 8);
  for (int index = 1; index <= 7; ++index) {
    EXPECT_EQ(model.names[static_cast<std::size_t>(index)], "joint_" + std::to_string(index));
  }
  EXPECT_TRUE(model.existFrame("tool_frame"));
  EXPECT_TRUE(model.existFrame("end_effector_link"));
  EXPECT_NEAR(model.gravity.linear().z(), -kortex_bringup::kUprightGravity, 1.0e-12);

  const Estimator::Vector7d pose = bentPose();
  const Estimator::Vector7d zero = Estimator::Vector7d::Zero();
  const SampleDynamics dynamics = evaluate(estimator, pose, zero, zero);
  EXPECT_GT(dynamics.torque.norm(), 0.1);
  const auto estimated = estimator.estimate(pose, zero, zero, -dynamics.torque);
  ASSERT_TRUE(estimated.has_value());
  EXPECT_LT(estimated->force_magnitude, 1.0e-6);
}

TEST(EndEffectorForceEstimator, RejectsUnknownFrameAndInvalidDamping)
{
  EXPECT_THROW(
    Estimator(TEST_URDF_PATH, "not_a_frame"), std::runtime_error);
  EXPECT_THROW(
    Estimator(TEST_URDF_PATH, ""), std::runtime_error);
  EXPECT_THROW(
    Estimator(TEST_URDF_PATH, "gen3_end_effector_link", 0.0), std::invalid_argument);
  EXPECT_THROW(
    Estimator(TEST_URDF_PATH, "gen3_end_effector_link",
    std::numeric_limits<double>::quiet_NaN()),
    std::invalid_argument);
}
