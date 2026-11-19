#include <cmath>
#include <algorithm>
#include <chrono>
#include <random>
#include <gtest/gtest.h>
#include "kortex_bringup/cartesian_control.hpp"
#include "kortex_bringup/cartesian_impedance_controller.hpp"
#include "kortex_bringup/cartesian_safety.hpp"

using namespace kortex_bringup;
namespace
{
JointVector lower() {JointVector q; q << -2*M_PI,-2.24,-2*M_PI,-2.57,-2*M_PI,-2.09,-2*M_PI; return q;}
JointVector upper() {return -lower();}
IKOptions offline() {IKOptions o; o.timeout=0.1; o.max_iterations=60; return o;}
JointVector pose() {JointVector q; q << .2,.7,-.3,-1.1,.4,.8,-.2; return q;}
void expectPose(const CartesianPose & a, const CartesianPose & b)
{
  EXPECT_LT((a.position-b.position).norm(),0.0001);
  EXPECT_LT(a.orientation.angularDistance(b.orientation),0.001);
}
TEST(CartesianReference, RetargetDoesNotResetVelocityAndQuaternionSignIsEquivalent)
{
  CartesianReference r;
  CartesianPose p;
  r.reset(p);
  double previous=0, min_v=1e9, max_v=0;
  for(int step=0;step<3000;++step) {
    if(step%30==0) {p.position.x()=step*.001*.02; r.set_target(p,{.03,.1,300});}
    const auto q=r.advance(.001);
    const double v=(q.position.x()-previous)/.001;
    previous=q.position.x();
    if(step>1000) {min_v=std::min(min_v,v); max_v=std::max(max_v,v);}
  }
  EXPECT_GT(min_v,.0199); EXPECT_LT(max_v,.0201);
  p=r.pose(); p.orientation.coeffs()*=-1;
  r.set_target(p,{.03,.1,300});
  EXPECT_LT(r.advance(.001).orientation.angularDistance(Eigen::Quaterniond::Identity()),1e-12);
}
TEST(CartesianIK, ExactModelRoundTripsAndAnalyticSeedsExist)
{
  CartesianControl c(TEST_URDF_PATH,"gen3_end_effector_link",{},offline(),lower(),upper());
  std::mt19937 rng(42); std::uniform_real_distribution<double> offset(-.18,.18);
  int seed_count=0;
  for(int sample=0;sample<100;++sample) {
    JointVector goal=pose();
    for(int i=0;i<7;++i) {goal[i]+=offset(rng)*4;}
    const auto target=c.forward(goal);
    JointVector seed=goal;
    for(int i=0;i<7;++i) {seed[i]=std::clamp(seed[i]+offset(rng),lower()[i],upper()[i]);}
    seed_count+=!c.analytic_candidates(target,seed).empty();
    JointVector answer;
    ASSERT_TRUE(c.inverse(target,seed,answer)) << sample << " " << c.last_ik_error();
    expectPose(c.forward(answer),target);
    EXPECT_TRUE((answer.array()>=lower().array()).all());
    EXPECT_TRUE((answer.array()<=upper().array()).all());
  }
  EXPECT_GT(seed_count,90);
}
TEST(CartesianIK, GeometricCandidatesRefineAgainstRealOffsets)
{
  CartesianControl c(TEST_URDF_PATH,"gen3_end_effector_link",{},offline(),lower(),upper());
  const auto target=c.forward(pose());
  const auto seeds=c.analytic_candidates(target,JointVector::Zero());
  ASSERT_FALSE(seeds.empty());
  bool refined=false;
  for(const auto & seed:seeds) {
    JointVector answer;
    if(c.inverse(target,seed,answer)) {expectPose(c.forward(answer),target); refined=true; break;}
  }
  EXPECT_TRUE(refined);
}
TEST(CartesianIK, PreservesMultiTurnBranch)
{
  CartesianControl c(TEST_URDF_PATH,"gen3_end_effector_link",{},offline(),lower(),upper());
  JointVector seed=pose(); seed[0]=3.12; seed[6]=-5.8;
  JointVector goal=seed; goal[0]=3.16; goal[6]-=.02;
  JointVector result;
  ASSERT_TRUE(c.inverse(c.forward(goal),seed,result));
  EXPECT_GT(result[0],3.0); EXPECT_LT(result[6],-5.0);
  EXPECT_LT((result-seed).norm(),.2);
  expectPose(c.forward(result),c.forward(goal));
}
TEST(CartesianIK, InvalidUnreachableAndTimeoutLeaveOutputUntouched)
{
  IKOptions options=offline(); options.timeout=.002;
  CartesianControl c(TEST_URDF_PATH,"gen3_end_effector_link",{},options,lower(),upper());
  CartesianPose target; target.position.x()=10;
  JointVector out=JointVector::Constant(123);
  EXPECT_FALSE(c.inverse(target,pose(),out));
  EXPECT_TRUE((out.array()==123).all());
  target.position.x()=NAN; EXPECT_FALSE(c.inverse(target,pose(),out));
  target.position.setZero(); target.orientation.coeffs().setZero();
  EXPECT_FALSE(c.inverse(target,pose(),out));
  options.timeout=1e-12;
  CartesianControl timeout(TEST_URDF_PATH,"gen3_end_effector_link",{},options,lower(),upper());
  EXPECT_FALSE(timeout.inverse(c.forward(pose()),pose(),out));
  EXPECT_TRUE((out.array()==123).all());
}
TEST(CartesianControl, PositionStepsRespectVelocityAndRetargetContinuously)
{
  CartesianControl c(TEST_URDF_PATH,"gen3_end_effector_link",{},offline(),lower(),upper());
  JointVector q=pose(); c.initialize(q);
  auto target=c.forward(q); target.position.x()+=.02;
  c.set_target(target,{.03,.1,300});
  const JointVector velocity=JointVector::Constant(.2);
  int accepted=0;
  for(int i=0;i<3000;++i) {
    JointVector next;
    const bool ok=c.position_step(.001,q,velocity,next);
    EXPECT_LE((next-q).cwiseAbs().maxCoeff(),.00020000001);
    if(ok) {++accepted;}
    q=next;
  }
  EXPECT_GT(accepted,2900);
  expectPose(c.forward(q),target);
}
TEST(CartesianControl, ImpedanceServoJFKDoesNotChangePostureReference)
{
  CartesianControl a(TEST_URDF_PATH,"gen3_end_effector_link",{},offline(),lower(),upper());
  CartesianImpedanceController::Gains gains;
  gains.stiffness << 500,500,500,100,100,100;
  gains.damping << 20,20,20,4.472135955,4.472135955,4.472135955;
  CartesianImpedanceController original(TEST_URDF_PATH,"gen3_end_effector_link",gains);
  const JointVector home=pose(); a.initialize(home);
  original.reset(home,original.computePose(home));
  JointVector target=home; target[4]+=.05;
  const auto fk=a.forward(target);
  a.set_target(fk,{.03,.1,300});
  for(int i=0;i<100;++i) {
    const JointVector measured=home+JointVector::Constant(.01);
    const JointVector velocity=JointVector::Constant(.02);
    const auto actual=a.impedance(measured,velocity,.001);
    const auto reference=a.reference_pose();
    original.setDesiredPose(pinocchio::SE3(reference.orientation.toRotationMatrix(),reference.position));
    EXPECT_TRUE(actual.isApprox(original.computeTorque(measured,velocity),1e-9));
  }
  EXPECT_TRUE(a.impedance(home,JointVector::Zero(),.001).allFinite());
}
TEST(CartesianSafety, RejectsBaseActuatorAndNonfiniteFeedback)
{
  CycleFeedback feedback; feedback.actuators.resize(7);
  EXPECT_NO_THROW(validate_cartesian_feedback(feedback));
  feedback.base_fault_a=1; EXPECT_THROW(validate_cartesian_feedback(feedback),std::runtime_error);
  feedback.base_fault_a=0; feedback.actuators[3].fault_b=2;
  EXPECT_THROW(validate_cartesian_feedback(feedback),std::runtime_error);
  feedback.actuators[3].fault_b=0; feedback.actuators[5].velocity_deg_s=NAN;
  EXPECT_THROW(validate_cartesian_feedback(feedback),std::runtime_error);
  feedback.actuators.clear(); EXPECT_THROW(validate_cartesian_feedback(feedback),std::runtime_error);
}
TEST(CartesianSafety, EffortLimitIsAppliedAfterDynamicsAndRejectsNonfiniteTorque)
{
  JointVector torque; torque << 50,-50,2,40,-12,12,1;
  JointVector limits; limits << 39,39,39,39,9,9,9;
  JointVector expected; expected << 39,-39,2,39,-9,9,1;
  EXPECT_TRUE(limit_cartesian_torque(torque,limits).isApprox(expected));
  torque[0]=NAN; EXPECT_THROW(limit_cartesian_torque(torque,limits),std::runtime_error);
}
}  // namespace

TEST(CartesianTiming, DefaultBudgetTracksReachableStream)
{
  CartesianControl c(TEST_URDF_PATH,"gen3_end_effector_link",{},IKOptions{},lower(),upper());
  JointVector q=pose(); c.initialize(q);
  const auto home=c.forward(q);
  std::vector<double> durations;
  int accepted=0;
  for(int i=0;i<1500;++i) {
    if(i%30==0) {
      auto target=home;
      target.position.x()+=.002*std::sin(i*.001*2);
      c.set_target(target,{.03,.1,300});
    }
    JointVector next;
    const auto start=std::chrono::steady_clock::now();
    const bool ok=c.position_step(.001,q,JointVector::Constant(1.2),next);
    const double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
    if(i>20) {durations.push_back(us);}
    if(ok) {++accepted;}
    q=next;
  }
  std::sort(durations.begin(),durations.end());
  RecordProperty("step_p95_us",std::to_string(durations[durations.size()*95/100]));
  RecordProperty("step_max_us",std::to_string(durations.back()));
  EXPECT_GT(accepted,1450);
}
TEST(CartesianIK, NearStraightArmAndNearJointLimits)
{
  CartesianControl c(TEST_URDF_PATH,"gen3_end_effector_link",{},offline(),lower(),upper());
  JointVector seed=JointVector::Zero();
  JointVector goal=seed; goal[1]=.01; goal[3]=-.02;
  JointVector result;
  ASSERT_TRUE(c.inverse(c.forward(goal),seed,result));
  expectPose(c.forward(result),c.forward(goal));
  seed=pose(); seed[0]=6.27; seed[1]=2.23; seed[3]=-2.56; seed[5]=2.08;
  goal=seed; goal[1]-=.01; goal[3]+=.01;
  ASSERT_TRUE(c.inverse(c.forward(goal),seed,result));
  expectPose(c.forward(result),c.forward(goal));
  EXPECT_TRUE((result.array()<=upper().array()).all());
  EXPECT_TRUE((result.array()>=lower().array()).all());
}
