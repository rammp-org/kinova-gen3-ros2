#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rammp_arm_interfaces/action/go_to_ee_pose.hpp"
#include "kinova_gen3_ros2/curobo_plan_client.h"
#include "kinova_gen3_ros2/goal_router.h"
#include "kinova_gen3_ros2/goto_ee_pose_server.h"
#include "kinova_lowlevel/interface/ports.h"
#include "fake_curobo_server.h"
using namespace std::chrono_literals;
using namespace kinova::interface;
using GoToEEPose = rammp_arm_interfaces::action::GoToEEPose;

namespace {
// Stand-in for the Supervisor: records the submitted goal and, on accept,
// immediately drives the router as if execution completed successfully.
struct FakeSupervisor : public CommandSink {
  ActionServerPort &port;
  bool accept = true;
  bool got_goal = false;
  TrajectoryGoal last_goal;
  explicit FakeSupervisor(ActionServerPort &p) : port(p) {}
  GoalResponse on_trajectory_goal(const TrajectoryGoal &g) override {
    last_goal = g;
    got_goal = true;
    return accept ? GoalResponse::kAccept : GoalResponse::kReject;
  }
  void on_trajectory_accepted(const GoalId &id,
                              const TrajectoryGoal &) override {
    TrajectoryResult r;
    r.error_code = result_code::kSuccessful;
    r.final_error = kinova::JointVec::Zero();
    port.settle(id, r); // simulate immediate successful execution
  }
  CancelResponse on_trajectory_cancel(const CancelRequest &req) override {
    TrajectoryResult r;
    r.error_code = result_code::kPreempted;
    port.settle(req.id, r);
    return CancelResponse::kAccept;
  }
  GainsResult on_set_gains(const GainsRequest &) override { return {}; }
  // Ownership revocation and /estop both land here; recorded, not acted on.
  bool halted = false;
  HaltReason halt_reason{};
  void on_halt(HaltReason why) override {
    halted = true;
    halt_reason = why;
  }
  // The measured configuration the arm is standing in. stamp_s must be > 0:
  // the supervisor only stores a snapshot after a SUCCESSFUL feedback read, so
  // a zero stamp means "no measurement yet", not "the arm is at zero".
  kinova::JointVec q_meas = kinova::JointVec::Zero();
  double stamp_s = 1.0;
  ArmState on_query_state() override {
    ArmState s;
    s.q = q_meas;
    s.stamp_s = stamp_s;
    return s;
  }
};
// Cancels and joins the spin thread on ANY exit, so an early return from a
// failed ASSERT_* cannot destroy a joinable thread -- which calls
// std::terminate and replaces the gtest diagnostic with a bare SIGABRT.
class SpinThread {
public:
  explicit SpinThread(rclcpp::Executor &ex)
      : ex_(ex), t_([&ex] { ex.spin(); }) {}
  ~SpinThread() {
    ex_.cancel();
    if (t_.joinable())
      t_.join();
  }
  SpinThread(const SpinThread &) = delete;
  SpinThread &operator=(const SpinThread &) = delete;

private:
  rclcpp::Executor &ex_;
  std::thread t_;
};

// A Supervisor stand-in that models the real ordering constraint the arm node
// lives under: a cancel only stops motion if it reaches the supervisor AFTER
// the goal has been handed over. The real Supervisor queues both on one FIFO
// inbox, so a cancel delivered first drains against no active goal and is
// silently lost -- and the trajectory then runs to completion.
//
// It blocks inside on_trajectory_goal until the test releases it, which pins
// the cancel to exactly the window between the supervisor accepting the goal
// and the server handing it over. Ordering is recorded, not timed.
struct OrderingSupervisor : public CommandSink {
  ActionServerPort &port;
  std::promise<void> in_goal;       // fires once on_trajectory_goal is entered
  std::shared_future<void> release; // test releases it after the cancel lands
  std::mutex m;
  std::vector<std::string> calls; // "goal" / "accepted" / "cancel"

  explicit OrderingSupervisor(ActionServerPort &p) : port(p) {}
  void note(const char *what) {
    std::lock_guard<std::mutex> l(m);
    calls.emplace_back(what);
  }
  std::vector<std::string> log() {
    std::lock_guard<std::mutex> l(m);
    return calls;
  }

  GoalResponse on_trajectory_goal(const TrajectoryGoal &) override {
    note("goal");
    in_goal.set_value();
    if (release.valid())
      release.wait();
    return GoalResponse::kAccept;
  }
  void on_trajectory_accepted(const GoalId &, const TrajectoryGoal &) override {
    note("accepted"); // deliberately does NOT settle: the motion is "running"
  }
  CancelResponse on_trajectory_cancel(const CancelRequest &req) override {
    note("cancel");
    TrajectoryResult r;
    r.error_code = result_code::kPreempted;
    r.final_error = kinova::JointVec::Zero();
    port.settle(req.id, r);
    return CancelResponse::kAccept;
  }
  GainsResult on_set_gains(const GainsRequest &) override { return {}; }
  void on_halt(HaltReason) override { note("halt"); }
  // stamp_s > 0 marks the state as actually measured. The server refuses goals
  // when it is zero, because Supervisor::pump_loop only stores a snapshot after
  // a successful feedback read and {q=Zero, stamp_s=0} would otherwise be
  // executed as if the arm were really at zero.
  ArmState on_query_state() override {
    ArmState s;
    s.stamp_s = 1.0;
    return s;
  }
};

struct DummyPort : public ActionServerPort { // default router port; unused here
  void publish_feedback(const GoalId &, const TrajectoryFeedback &) override {}
  void settle(const GoalId &, const TrajectoryResult &) override {}
};

// Send a GoToEEPose goal and block for its result code.
int send_and_get_code(rclcpp::Node::SharedPtr node, const std::string &frame) {
  auto client = rclcpp_action::create_client<GoToEEPose>(node, "go_to_ee_pose");
  if (!client->wait_for_action_server(5s))
    return 999;
  GoToEEPose::Goal goal;
  goal.target.header.frame_id = frame;
  std::promise<int> code;
  auto fut = code.get_future();
  rclcpp_action::Client<GoToEEPose>::SendGoalOptions opts;
  opts.result_callback =
      [&](const rclcpp_action::ClientGoalHandle<GoToEEPose>::WrappedResult
              &wr) {
        code.set_value(wr.result ? wr.result->error_code : -12345);
      };
  client->async_send_goal(goal, opts);
  if (fut.wait_for(8s) != std::future_status::ready)
    return 888;
  return fut.get();
}
} // namespace

class GotoServerTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(GotoServerTest, PlanSuccessDrivesTrajectoryAndSucceeds) {
  auto node = std::make_shared<rclcpp::Node>("goto_it");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin([&] { ex.spin(); });

  const int code = send_and_get_code(node, "arm_mount");
  EXPECT_EQ(code, result_code::kSuccessful);
  EXPECT_TRUE(sup.got_goal);
  EXPECT_EQ(sup.last_goal.trajectory.points.size(), 3u);
  EXPECT_EQ(sup.last_goal.control_mode, ControlModeKind::kPosition);

  ex.cancel();
  spin.join();
}

// base_link is refused at the goal gate, before any planning: a client's
// base_link numbers must not be silently read in arm_mount (they differ by 30°
// on flatbot).
TEST_F(GotoServerTest, ABaseLinkGoalIsRejectedBeforePlanning) {
  auto node = std::make_shared<rclcpp::Node>("goto_it_base_link");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  auto client = rclcpp_action::create_client<GoToEEPose>(node, "go_to_ee_pose");
  ASSERT_TRUE(client->wait_for_action_server(5s));
  GoToEEPose::Goal goal;
  goal.target.header.frame_id = "base_link";
  auto gh_fut = client->async_send_goal(goal);
  ASSERT_EQ(gh_fut.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(gh_fut.get(), nullptr); // rejected
  EXPECT_FALSE(sup.got_goal);
}

// A cancel accepted while the server is handing the planned trajectory to the
// supervisor must still stop the arm. Before the fix the cancel was ACCEPTed
// and then dropped: it either hit planner_.cancel() on an already-finished
// plan, or reached the supervisor AHEAD of the goal, where it drained against
// nothing. Either way the client saw a cancel it never got, and the arm
// executed the entire cuRobo motion at planned speed.
TEST_F(GotoServerTest, CancelDuringHandoverStillReachesTheSupervisor) {
  auto node = std::make_shared<rclcpp::Node>("goto_it_cancelwin");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  OrderingSupervisor sup(router);
  auto gate = std::make_shared<std::promise<void>>();
  sup.release = gate->get_future().share();
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  auto client = rclcpp_action::create_client<GoToEEPose>(node, "go_to_ee_pose");
  ASSERT_TRUE(client->wait_for_action_server(5s));
  GoToEEPose::Goal goal;
  goal.target.header.frame_id = "arm_mount";
  auto gh_fut = client->async_send_goal(goal);
  ASSERT_EQ(gh_fut.wait_for(5s), std::future_status::ready);
  auto gh = gh_fut.get();
  ASSERT_TRUE(gh);

  // Wait until the server is inside the handover, then cancel and release it.
  ASSERT_EQ(sup.in_goal.get_future().wait_for(5s), std::future_status::ready);
  auto cancel_fut = client->async_cancel_goal(gh);
  ASSERT_EQ(cancel_fut.wait_for(5s), std::future_status::ready);
  gate->set_value();

  // The supervisor must be told to cancel, and only AFTER it owns the goal.
  std::vector<std::string> seen;
  for (int i = 0; i < 100; ++i) {
    seen = sup.log();
    if (seen.size() >= 3)
      break;
    std::this_thread::sleep_for(50ms);
  }
  ASSERT_GE(seen.size(), 3u)
      << "supervisor never saw the cancel; the arm would "
         "have run the whole trajectory";
  EXPECT_EQ(seen[0], "goal");
  EXPECT_EQ(seen[1], "accepted");
  EXPECT_EQ(seen[2], "cancel") << "cancel must arrive after the handover";
}

// The planner must not have to discover where the arm is: kinova_gen3_node owns
// the measured joint state and states it in the plan request.
TEST_F(GotoServerTest, PlanRequestCarriesTheMeasuredStartConfiguration) {
  auto node = std::make_shared<rclcpp::Node>("goto_it_start");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  sup.q_meas << 0.11, -0.22, 0.33, -0.44, 0.55, -0.66, 0.77;
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  const int code = send_and_get_code(node, "arm_mount");
  EXPECT_EQ(code, result_code::kSuccessful);

  const std::vector<double> seen = fake.last_start_joints();
  ASSERT_EQ(seen.size(), static_cast<size_t>(kinova::kNumJoints))
      << "planner was left to source the start state itself";
  for (int i = 0; i < kinova::kNumJoints; ++i)
    EXPECT_DOUBLE_EQ(seen[i], sup.q_meas[i]) << "joint_" << (i + 1);
}

// Supervisor::pump_loop stores a snapshot ONLY after a successful feedback
// read, and a default-constructed ArmState is {q = Zero, stamp_s = 0}. Before
// the first good frame, sending that q as the start state is indistinguishable
// from a real measurement, and cuRobo would plan from the fully-extended zero
// pose. The goal must be refused instead -- the loud failure this replaced
// lived on the planner side ("no fresh joint state on /joint_states").
TEST_F(GotoServerTest, GoalIsRefusedWhenNoJointStateHasBeenMeasuredYet) {
  auto node = std::make_shared<rclcpp::Node>("goto_it_nostate");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  sup.stamp_s = 0.0; // no successful feedback read has happened
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  SpinThread spin(ex);

  auto client = rclcpp_action::create_client<GoToEEPose>(node, "go_to_ee_pose");
  ASSERT_TRUE(client->wait_for_action_server(5s));
  GoToEEPose::Goal goal;
  goal.target.header.frame_id = "arm_mount";
  auto fut = client->async_send_goal(goal);
  ASSERT_EQ(fut.wait_for(5s), std::future_status::ready);
  EXPECT_FALSE(fut.get())
      << "goal must be refused when the arm state is unknown";
  EXPECT_TRUE(fake.last_start_joints().empty())
      << "the planner must not have been asked to plan from a fabricated pose";
}

// Finding #2 (fail-loud on planned-trajectory width): the fake planner reports
// SUCCESS but its first point carries only 4 positions instead of 7.
// on_plan_done must reject this before mapping/submitting rather than let
// to_trajectory_goal's zero-fill silently mis-map a short point onto the arm.
TEST_F(GotoServerTest, PlanSuccessWithMalformedWidthSettlesPlanningFailed) {
  auto node = std::make_shared<rclcpp::Node>("goto_it4");
  kinova_gen3_ros2::test::FakeCuroboServer fake(
      node, /*succeed=*/true, /*n_points=*/3, /*reject=*/false, /*gate=*/{},
      /*started=*/nullptr, /*reject_cancel=*/false, /*bad_width=*/true);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin([&] { ex.spin(); });

  const int code = send_and_get_code(node, "arm_mount");
  EXPECT_EQ(code, result_code::kPlanningFailed);
  EXPECT_FALSE(sup.got_goal);

  ex.cancel();
  spin.join();
}

// Issue #11: positions are mapped by index, so a plan whose joint_names come in
// another order (a reordered planner config) would drive the wrong joints. It
// is refused, never executed.
TEST_F(GotoServerTest, PlanInAnotherJointOrderSettlesPlanningFailed) {
  auto node = std::make_shared<rclcpp::Node>("goto_names");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true);
  fake.set_joint_names({"arm_joint_2", "arm_joint_1", "arm_joint_3",
                        "arm_joint_4", "arm_joint_5", "arm_joint_6",
                        "arm_joint_7"});
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin([&] { ex.spin(); });

  const int code = send_and_get_code(node, "arm_mount");
  EXPECT_EQ(code, result_code::kPlanningFailed);
  EXPECT_FALSE(sup.got_goal);

  ex.cancel();
  spin.join();
}

TEST_F(GotoServerTest, PlanFailureSettlesPlanningFailed) {
  auto node = std::make_shared<rclcpp::Node>("goto_it2");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/false);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin([&] { ex.spin(); });

  const int code = send_and_get_code(node, "arm_mount");
  EXPECT_EQ(code, result_code::kPlanningFailed);
  EXPECT_FALSE(sup.got_goal);

  ex.cancel();
  spin.join();
}

// Finding #1 (cancel-then-execute): the goal is canceled WHILE still planning,
// but the (uninterruptible, per reject_cancel) fake planner still succeeds
// afterwards. on_plan_done must re-check is_canceling() on the plan-success
// path and settle PREEMPTED without ever submitting to the CommandSink.
//
// Deterministic sequencing, no sleeps: a gate blocks the fake planner's
// execute() until released; a "started" promise proves planning is in flight
// (and thus the goal is already recorded in GoToEEPoseServer's goals_ map)
// before the client cancels; async_cancel_goal's future only resolves after
// rclcpp_action has already flipped the outer goal's state to CANCELING on
// the server side, so releasing the gate afterwards deterministically races
// the plan success against an already-accepted cancel -- not a real race at
// the test level.
TEST_F(GotoServerTest, CancelDuringPlanningThenPlanSucceedsSettlesPreempted) {
  auto node = std::make_shared<rclcpp::Node>("goto_it3");
  auto started = std::make_shared<std::promise<void>>();
  auto started_future = started->get_future();
  std::promise<void> release;
  std::shared_future<void> gate = release.get_future().share();

  kinova_gen3_ros2::test::FakeCuroboServer fake(
      node, /*succeed=*/true, /*n_points=*/3, /*reject=*/false, gate, started,
      /*reject_cancel=*/true);
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin([&] { ex.spin(); });

  // FakeCuroboServer's action server sits on node's default (MutuallyExclusive)
  // callback group and is about to block inside execute(). Put the test's own
  // GoToEEPose client on a SEPARATE group so its cancel-response processing
  // isn't starved behind that blocked callback.
  auto client_grp =
      node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto client = rclcpp_action::create_client<GoToEEPose>(node, "go_to_ee_pose",
                                                         client_grp);
  ASSERT_TRUE(client->wait_for_action_server(5s));
  GoToEEPose::Goal goal;
  goal.target.header.frame_id = "arm_mount";

  std::promise<int> code_promise;
  auto code_future = code_promise.get_future();
  rclcpp_action::Client<GoToEEPose>::SendGoalOptions opts;
  opts.result_callback =
      [&](const rclcpp_action::ClientGoalHandle<GoToEEPose>::WrappedResult
              &wr) {
        code_promise.set_value(wr.result ? wr.result->error_code : -12345);
      };
  auto goal_handle_future = client->async_send_goal(goal, opts);
  ASSERT_EQ(goal_handle_future.wait_for(5s), std::future_status::ready);
  auto goal_handle = goal_handle_future.get();
  ASSERT_NE(goal_handle, nullptr);

  // Block until the fake cuRobo server has actually entered execute() (i.e.
  // GoToEEPoseServer has already recorded the goal, still non-executing).
  ASSERT_EQ(started_future.wait_for(5s), std::future_status::ready);

  // Cancel the outer GoToEEPose goal; the future only resolves once the
  // server has already accepted the cancel (goal state -> CANCELING).
  auto cancel_future = client->async_cancel_goal(goal_handle);
  ASSERT_EQ(cancel_future.wait_for(5s), std::future_status::ready);

  // Now let the fake planner "finish" -- it still reports success even
  // though its own cancel was rejected, modeling a planner that committed
  // to an answer before honoring the cancel request.
  release.set_value();

  ASSERT_EQ(code_future.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(code_future.get(), result_code::kPreempted);
  EXPECT_FALSE(sup.got_goal);

  ex.cancel();
  spin.join();
}

namespace {
// Everything the Task-4 tests need from one goal: the code (or 904 if the
// server refused it), plus what reached the planner and the supervisor.
constexpr int kRefused = 904;
int send_goal(rclcpp::Node::SharedPtr node, const GoToEEPose::Goal &goal) {
  auto client = rclcpp_action::create_client<GoToEEPose>(node, "go_to_ee_pose");
  if (!client->wait_for_action_server(5s))
    return 999;
  std::promise<int> code;
  auto fut = code.get_future();
  rclcpp_action::Client<GoToEEPose>::SendGoalOptions opts;
  opts.result_callback =
      [&](const rclcpp_action::ClientGoalHandle<GoToEEPose>::WrappedResult
              &wr) {
        code.set_value(wr.result ? wr.result->error_code : -12345);
      };
  auto gh = client->async_send_goal(goal, opts);
  if (gh.wait_for(5s) != std::future_status::ready)
    return 888;
  if (gh.get() == nullptr)
    return kRefused;
  if (fut.wait_for(8s) != std::future_status::ready)
    return 888;
  return fut.get();
}

GoToEEPose::Goal base_goal() {
  GoToEEPose::Goal g;
  g.target.header.frame_id = "arm_mount";
  return g;
}

// Builds the standard rig; the test body only changes the goal.
struct Rig {
  rclcpp::Node::SharedPtr node;
  kinova_gen3_ros2::test::FakeCuroboServer fake;
  rclcpp::CallbackGroup::SharedPtr grp;
  kinova_gen3_ros2::CuroboPlanClient planner;
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router;
  kinova_gen3_ros2::GoToEEPoseServer server;
  FakeSupervisor sup;
  rclcpp::executors::MultiThreadedExecutor ex;
  std::unique_ptr<SpinThread> spin;
  explicit Rig(const std::string &name,
               kinova_gen3_ros2::GoToEEPoseServer::ToolPoseFn tool_pose = {})
      : node(std::make_shared<rclcpp::Node>(name)), fake(node, true, 3),
        grp(node->create_callback_group(rclcpp::CallbackGroupType::Reentrant)),
        planner(node, grp), router(dummy),
        server(node, router, planner, grp,
               kinova_gen3_ros2::test::kArmJointNames, std::move(tool_pose)),
        sup(router) {
    server.set_command_sink(&sup);
    ex.add_node(node);
    spin = std::make_unique<SpinThread>(ex);
  }
};
} // namespace

TEST_F(GotoServerTest, AHeldGoalReachesThePlanner) {
  using ArmHold = rammp_arm_interfaces::action::GoToEEPose::Goal;
  using PlannerHold = rammp_curobo_interfaces::action::PlanToPose::Goal;
  // Both modes, because the translation is a switch: a case falling through to
  // the wrong constant would still pass if only one value were exercised.
  for (auto [arm, planner] :
       {std::pair{ArmHold::HOLD_LEVEL, PlannerHold::HOLD_LEVEL},
        std::pair{ArmHold::HOLD_FIXED, PlannerHold::HOLD_FIXED}}) {
    Rig r("goto_it_hold" + std::to_string(arm));
    auto goal = base_goal();
    goal.orientation_hold = arm;
    EXPECT_EQ(send_goal(r.node, goal), result_code::kSuccessful);
    EXPECT_EQ(r.fake.last_hold(), planner) << "mode " << int(arm);
  }
}

TEST_F(GotoServerTest, AnUnknownHoldModeIsRefusedNotTreatedAsFree) {
  // The dangerous failure is not a crash, it is a silently UNCONSTRAINED move
  // for a caller who asked for a held one -- that looks like success. So this
  // asserts both the refusal AND that nothing reached the planner.
  Rig r("goto_it_badhold");
  auto goal = base_goal();
  goal.orientation_hold = 7;
  EXPECT_EQ(send_goal(r.node, goal), kRefused);
  EXPECT_EQ(r.fake.pose_goals_received(), 0);
}

TEST_F(GotoServerTest, PreferredJointsReachThePlanner) {
  Rig r("goto_it_preferred");
  auto goal = base_goal();
  goal.preferred_joints = {0.47, 0.26, 3.12, -2.27, 0.0, 0.96, 1.57};
  EXPECT_EQ(send_goal(r.node, goal), result_code::kSuccessful);
  EXPECT_EQ(r.fake.last_preferred_joints(), goal.preferred_joints);
}

TEST_F(GotoServerTest, AnUnusablePreferredJointsIsRefused) {
  Rig r("goto_it_badpreferred");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const std::vector<double> &bad :
       {std::vector<double>{0.0}, std::vector<double>(6, 0.0),
        std::vector<double>(8, 0.0),
        std::vector<double>{0.0, 0.0, 0.0, nan, 0.0, 0.0, 0.0},
        std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                            std::numeric_limits<double>::infinity()}}) {
    auto goal = base_goal();
    goal.preferred_joints = bad;
    EXPECT_EQ(send_goal(r.node, goal), kRefused)
        << bad.size() << " preferred joints";
  }
  EXPECT_EQ(r.fake.pose_goals_received(), 0)
      << "a plan was dispatched: refusal did not happen at validate";
  EXPECT_FALSE(r.sup.got_goal);
}

TEST_F(GotoServerTest, SpeedScaleReachesTheTrajectoryGoal) {
  Rig r("goto_it_speed");
  auto goal = base_goal();
  goal.speed_scale = 0.5;
  EXPECT_EQ(send_goal(r.node, goal), result_code::kSuccessful);
  EXPECT_DOUBLE_EQ(r.sup.last_goal.speed_scale, 0.5);
}

// The whole "nothing changed for existing clients" claim in one place: a goal
// that sets none of the new fields plans unconstrained and runs at full speed.
TEST_F(GotoServerTest, AGoalUsingNoNewFieldsBehavesAsBefore) {
  Rig r("goto_it_legacy");
  EXPECT_EQ(send_goal(r.node, base_goal()), result_code::kSuccessful);
  EXPECT_EQ(r.fake.last_hold(),
            rammp_curobo_interfaces::action::PlanToPose::Goal::HOLD_NONE)
      << "a goal that asked for nothing reached the planner holding something";
  EXPECT_TRUE(r.fake.last_preferred_joints().empty())
      << "a goal that asked for nothing reached the planner preferring joints";
  EXPECT_DOUBLE_EQ(r.sup.last_goal.speed_scale, 1.0);
}

TEST_F(GotoServerTest, AnUnusableSpeedScaleIsRefused) {
  Rig r("goto_it_badspeed");
  for (double bad : {0.0, 1.5, std::numeric_limits<double>::quiet_NaN()}) {
    auto goal = base_goal();
    goal.speed_scale = bad;
    EXPECT_EQ(send_goal(r.node, goal), kRefused) << "speed_scale " << bad;
  }
  EXPECT_EQ(r.fake.pose_goals_received(), 0)
      << "a plan was dispatched: refusal did not happen at validate";
  EXPECT_FALSE(r.sup.got_goal);
}

// A planner that does not say it planned in arm_mount (cuRobo leaves
// header.frame_id unset): the plan is refused after planning and never reaches
// the supervisor.
TEST_F(GotoServerTest, APlanNotInArmMountIsRefused) {
  for (const std::string frame : {"", "base_link"}) {
    auto node = std::make_shared<rclcpp::Node>(
        "goto_it_tilted_" + (frame.empty() ? std::string("unset") : frame));
    kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                  /*n_points=*/3);
    fake.set_frame_id(frame);
    auto grp =
        node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
    DummyPort dummy;
    kinova_gen3_ros2::GoalRouter router(dummy);
    kinova_gen3_ros2::GoToEEPoseServer server(
        node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
    FakeSupervisor sup(router);
    server.set_command_sink(&sup);

    rclcpp::executors::MultiThreadedExecutor ex;
    ex.add_node(node);
    std::thread spin([&] { ex.spin(); });

    EXPECT_EQ(send_and_get_code(node, "arm_mount"),
              result_code::kPlanningFailed)
        << "frame '" << frame << "'";
    EXPECT_FALSE(sup.got_goal);

    ex.cancel();
    spin.join();
  }
}

// A planner that stamps arm_mount: executes.
TEST_F(GotoServerTest, APlanInArmMountExecutes) {
  auto node = std::make_shared<rclcpp::Node>("goto_it_tilted_arm_mount");
  kinova_gen3_ros2::test::FakeCuroboServer fake(node, /*succeed=*/true,
                                                /*n_points=*/3);
  fake.set_frame_id("arm_mount");
  auto grp = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, grp);
  DummyPort dummy;
  kinova_gen3_ros2::GoalRouter router(dummy);
  kinova_gen3_ros2::GoToEEPoseServer server(
      node, router, planner, grp, kinova_gen3_ros2::test::kArmJointNames);
  FakeSupervisor sup(router);
  server.set_command_sink(&sup);

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin([&] { ex.spin(); });

  EXPECT_EQ(send_and_get_code(node, "arm_mount"), result_code::kSuccessful);
  EXPECT_TRUE(sup.got_goal);

  ex.cancel();
  spin.join();
}

namespace {
// Where the node's kinematics put the tool, whatever the joints: 0.4 m out,
// 0.3 m up, rolled 90 deg about x.
kinova::Pose tool_at_test_pose(const std::vector<double> &) {
  kinova::Pose p;
  p.p = Eigen::Vector3d(0.4, 0.0, 0.3);
  p.R = Eigen::Quaterniond(std::sqrt(0.5), std::sqrt(0.5), 0.0, 0.0); // wxyz
  return p;
}
// A goal for that pose, with the tool rolled `extra_roll` further about x.
GoToEEPose::Goal goal_at_test_pose(double extra_roll = 0.0) {
  auto g = base_goal();
  g.target.pose.position.x = 0.4;
  g.target.pose.position.z = 0.3;
  g.target.pose.orientation.w = std::cos(M_PI / 4 + extra_roll / 2);
  g.target.pose.orientation.x = std::sin(M_PI / 4 + extra_roll / 2);
  return g;
}
} // namespace

// #98: asked for the pose its tool is already at, the arm is held, not
// planned. The goal is a millimetre off and names the orientation by the
// other quaternion of the pair (q and -q are one rotation).
TEST_F(GotoServerTest, AlreadyAtThePoseIsHeldNotPlanned) {
  Rig r("goto_it_there", tool_at_test_pose);
  r.sup.q_meas << 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7;
  auto goal = goal_at_test_pose();
  goal.target.pose.position.x += 0.001;
  goal.target.pose.orientation.w *= -1.0;
  goal.target.pose.orientation.x *= -1.0;

  EXPECT_EQ(send_goal(r.node, goal), result_code::kSuccessful);
  EXPECT_TRUE(r.fake.pose_targets_seen().empty()); // the planner was not asked
  // The supervisor is handed a hold at the measured configuration.
  ASSERT_TRUE(r.sup.got_goal);
  ASSERT_EQ(r.sup.last_goal.trajectory.points.size(), 1u);
  EXPECT_EQ(r.sup.last_goal.trajectory.points[0].q, r.sup.q_meas);
}

// 5 mm away is a move, and is planned.
TEST_F(GotoServerTest, APoseAFewMillimetresAwayIsStillPlanned) {
  Rig r("goto_it_near_pos", tool_at_test_pose);
  auto goal = goal_at_test_pose();
  goal.target.pose.position.z += 0.005;

  EXPECT_EQ(send_goal(r.node, goal), result_code::kSuccessful);
  EXPECT_EQ(r.fake.pose_targets_seen().size(), 1u);
  EXPECT_EQ(r.sup.last_goal.trajectory.points.size(), 3u);
}

// So is the same position with the tool 0.05 rad (2.9 deg) further round.
TEST_F(GotoServerTest, APoseTurnedAFewDegreesIsStillPlanned) {
  Rig r("goto_it_near_rot", tool_at_test_pose);

  EXPECT_EQ(send_goal(r.node, goal_at_test_pose(/*extra_roll=*/0.05)),
            result_code::kSuccessful);
  EXPECT_EQ(r.fake.pose_targets_seen().size(), 1u);
  EXPECT_EQ(r.sup.last_goal.trajectory.points.size(), 3u);
}

// A quaternion whose norm overflows cannot be normalised, so it names no
// orientation to compare: planned, and the planner's to refuse. Scaled down it
// would be a half turn about x, 90 deg from where the tool is.
TEST_F(GotoServerTest, AQuaternionTooLargeToNormaliseIsStillPlanned) {
  Rig r("goto_it_huge_quat", tool_at_test_pose);
  auto goal = goal_at_test_pose();
  goal.target.pose.orientation.w = 0.0;
  goal.target.pose.orientation.x = 1e200;

  EXPECT_EQ(send_goal(r.node, goal), result_code::kSuccessful);
  EXPECT_EQ(r.fake.pose_targets_seen().size(), 1u);
}
