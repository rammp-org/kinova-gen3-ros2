#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rammp_arm_interfaces/action/go_to_joint_config.hpp"
#include "kinova_gen3_ros2/curobo_plan_client.h"
#include "kinova_gen3_ros2/goal_router.h"
#include "kinova_gen3_ros2/goto_joint_config_server.h"
#include "kinova_lowlevel/interface/ports.h"
#include "fake_curobo_server.h"
#include "planned_move_test_fixture.h"
using namespace std::chrono_literals;
using namespace kinova::interface;
using GoToJointConfig = rammp_arm_interfaces::action::GoToJointConfig;

namespace {
const std::array<double, 7> kTarget = {0.0, 0.262, 3.142, -2.269,
                                       0.0, 0.96,  1.571};

// Send a goal and block for its result code; kGoalRejected if not accepted.
int send_and_get_code(rclcpp::Node::SharedPtr node,
                      const std::array<double, 7> &joints,
                      double speed_scale = 1.0, uint8_t control_mode = 0,
                      uint8_t gains_profile = 0) {
  auto client =
      rclcpp_action::create_client<GoToJointConfig>(node, "go_to_joint_config");
  if (!client->wait_for_action_server(5s))
    return kServerMissing;
  GoToJointConfig::Goal goal;
  goal.target_joints = joints;
  goal.speed_scale = speed_scale;
  goal.control_mode = control_mode;
  goal.gains.profile = gains_profile;
  std::promise<int> code;
  auto fut = code.get_future();
  rclcpp_action::Client<GoToJointConfig>::SendGoalOptions opts;
  opts.result_callback =
      [&](const rclcpp_action::ClientGoalHandle<GoToJointConfig>::WrappedResult
              &wr) {
        code.set_value(wr.result ? wr.result->error_code : kNoResult);
      };
  auto gh_future = client->async_send_goal(goal, opts);
  if (gh_future.wait_for(5s) != std::future_status::ready)
    return kTimedOut;
  if (gh_future.get() == nullptr)
    return kGoalRejected; // never accepted
  if (fut.wait_for(8s) != std::future_status::ready)
    return kTimedOut;
  return fut.get();
}
} // namespace

class GotoJointConfigTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(GotoJointConfigTest, PlanSuccessDrivesTrajectoryAndSucceeds) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_it1");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  EXPECT_EQ(send_and_get_code(node, kTarget), result_code::kSuccessful);
  EXPECT_TRUE(sup.got_goal);
  EXPECT_EQ(sup.last_goal.trajectory.points.size(), 3u);
  EXPECT_EQ(sup.last_goal.control_mode, ControlModeKind::kPosition);
}

TEST_F(GotoJointConfigTest, PlanFailureSettlesPlanningFailed) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_it2");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/false);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  EXPECT_EQ(send_and_get_code(node, kTarget), result_code::kPlanningFailed);
  EXPECT_FALSE(sup.got_goal) << "a failed plan must never reach the supervisor";
}

// float64[7] makes a wrong joint COUNT unrepresentable, so finiteness is the
// only reachable malformed goal. It must be rejected outright, not planned.
TEST_F(GotoJointConfigTest, NonFiniteTargetIsRejected) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_it3");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  auto bad = kTarget;
  bad[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(send_and_get_code(node, bad), kGoalRejected);
  EXPECT_FALSE(sup.got_goal);
}

// Refused before planning while a contact stop is latched, rather than planned
// and then refused by the driver with no reason.
TEST_F(GotoJointConfigTest, AGoalWhileContactLatchedIsRefusedBeforePlanning) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_contact");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  sup.contact.enabled = true;
  sup.contact.status.phase = kinova::ContactPhase::kLatched;
  server.set_command_sink(&sup);
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  EXPECT_EQ(send_and_get_code(node, kTarget), kGoalRejected);
  EXPECT_FALSE(sup.got_goal);
}

// A contact trips while the goal is still planning: the Supervisor refuses the
// planned trajectory, and the goal ends -11 CONTACT_STOP with the contact
// reason, not -1 INVALID_GOAL.
TEST_F(GotoJointConfigTest, AContactWhilePlanningEndsContactStop) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_contact_planning");
  auto started = std::make_shared<std::promise<void>>();
  auto started_future = started->get_future();
  std::promise<void> release;
  kinova_gen3_ros2::test::FakeCuroboServer fake(
      node, /*succeed=*/true, /*n_points=*/3, /*reject=*/false,
      release.get_future().share(), started);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  sup.contact.enabled = true;
  sup.contact.status.phase = kinova::ContactPhase::kArmed;
  server.set_command_sink(&sup);
  // The fake planner blocks the default group: the client gets its own.
  // Both are created before `spin`, so they outlive the executor: destroyed
  // while it spins, an executor thread waited on freed memory (#69).
  auto client_grp =
      node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto client = rclcpp_action::create_client<GoToJointConfig>(
      node, "go_to_joint_config", client_grp);
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);
  ASSERT_TRUE(client->wait_for_action_server(5s));
  GoToJointConfig::Goal goal;
  goal.target_joints = kTarget;
  std::promise<std::pair<int, std::string>> result;
  auto result_future = result.get_future();
  rclcpp_action::Client<GoToJointConfig>::SendGoalOptions opts;
  opts.result_callback =
      [&](const rclcpp_action::ClientGoalHandle<GoToJointConfig>::WrappedResult
              &wr) {
        result.set_value(wr.result ? std::make_pair(wr.result->error_code,
                                                    wr.result->error_string)
                                   : std::make_pair(kNoResult, std::string()));
      };
  auto gh_future = client->async_send_goal(goal, opts);
  ASSERT_EQ(gh_future.wait_for(5s), std::future_status::ready);
  ASSERT_NE(gh_future.get(), nullptr) << "accepted: nothing latched yet";
  ASSERT_EQ(started_future.wait_for(5s), std::future_status::ready);

  // The trip, while planning: latched, and the Supervisor refuses new work.
  sup.contact.status.phase = kinova::ContactPhase::kLatched;
  sup.contact.status.has_trip = true;
  sup.contact.status.last.joint = 1;
  sup.accept = false;
  release.set_value();

  ASSERT_EQ(result_future.wait_for(8s), std::future_status::ready);
  const auto [code, why] = result_future.get();
  EXPECT_EQ(code, result_code::kContactStop);
  EXPECT_NE(why.find("unexpected contact (joint 2)"), std::string::npos) << why;
}

TEST_F(GotoJointConfigTest, SpeedScaleReachesTheTrajectoryGoal) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_speed");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  EXPECT_EQ(send_and_get_code(node, kTarget, 0.5), result_code::kSuccessful);
  EXPECT_DOUBLE_EQ(sup.last_goal.speed_scale, 0.5);
}

// Impedance GoTo: planned by cuRobo exactly as a position GoTo, executed
// compliantly under the gains the goal named.
TEST_F(GotoJointConfigTest, ImpedanceModeAndGainsReachTheTrajectoryGoal) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_imp");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  EXPECT_EQ(send_and_get_code(
                node, kTarget, 1.0, /*control_mode=*/1,
                rammp_arm_interfaces::msg::ImpedanceGains::PROFILE_SOFT),
            result_code::kSuccessful);
  EXPECT_TRUE(sup.got_goal);
  EXPECT_EQ(sup.last_goal.control_mode, ControlModeKind::kImpedance);
  EXPECT_EQ(sup.last_goal.gains.profile, GainsProfile::kSoft);
  // Compliant execution gets the RELAXED divergence guard: error up to the
  // spring leash is the mode working, not the plan failing (0.60 > every
  // profile's leash). Position GoTo keeps 0.35.
  EXPECT_NEAR(sup.last_goal.path_tolerance[0], 0.60, 1e-12);
}

// Gains on a POSITION GoTo cannot act: rejected at submission, never planned.
TEST_F(GotoJointConfigTest, GainsOnAPositionGoalAreRefused) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_gains_bad");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  EXPECT_EQ(send_and_get_code(
                node, kTarget, 1.0, /*control_mode=*/0,
                rammp_arm_interfaces::msg::ImpedanceGains::PROFILE_STIFF),
            kGoalRejected);
  EXPECT_FALSE(sup.got_goal);
}

TEST_F(GotoJointConfigTest, AnUnusableSpeedScaleIsRefused) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_speed_bad");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  for (double bad : {0.0, 1.5, std::numeric_limits<double>::quiet_NaN()})
    EXPECT_EQ(send_and_get_code(node, kTarget, bad), kGoalRejected) << bad;
  EXPECT_FALSE(sup.got_goal);
}

// #98: a target the arm is already at is held, not planned. Joint 3 reads
// wrapped into (-pi, pi], as the transport reports a continuous joint.
TEST_F(GotoJointConfigTest, AlreadyAtTheTargetIsHeldNotPlanned) {
  auto node = std::make_shared<rclcpp::Node>("goto_jc_there");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToJointConfigServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);
  sup.q << 0.0, 0.262, 3.142 - 2.0 * M_PI, -2.269, 0.0, 0.96, 1.571;

  EXPECT_EQ(send_and_get_code(node, kTarget), result_code::kSuccessful);
  EXPECT_TRUE(fake.joint_holds_seen().empty()); // the planner was never asked
  ASSERT_TRUE(sup.got_goal);
  ASSERT_EQ(sup.last_goal.trajectory.points.size(), 1u);
  EXPECT_EQ(sup.last_goal.trajectory.points[0].q, sup.q);
}
