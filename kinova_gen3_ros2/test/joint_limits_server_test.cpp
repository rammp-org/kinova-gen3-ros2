// /recover_joint_limits and the "Joint limits" diagnostics task, against a fake
// Supervisor (two callables).
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>

#include <gtest/gtest.h>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "kinova_gen3_ros2/joint_limits_server.h"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using Trigger = std_srvs::srv::Trigger;
using diagnostic_msgs::msg::DiagnosticStatus;
using kinova::interface::JointLimitsState;
using kinova::interface::JointLimitsStatus;
using kinova::interface::RecoverResult;

namespace {
// A status is unchecked until the driver has read this run's feedback, so the
// ones below that stand for a reading say so.
JointLimitsStatus within_status() {
  JointLimitsStatus s;
  s.checked = true;
  return s;
}

JointLimitsStatus out_status() {
  JointLimitsStatus s;
  s.checked = true;
  s.state = JointLimitsState::kOutOfLimits;
  s.overshoot[3] = -0.104;
  s.message =
      "joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits";
  return s;
}

// A fake Supervisor: recover() answers `reply`; when accepted, a thread moves
// the status to `after` and bumps recoveries_done once `delay` has passed.
struct FakeSup {
  std::mutex m;
  JointLimitsStatus st = out_status();
  RecoverResult reply{true, "moving joint 4 back inside its limits"};
  JointLimitsStatus after = within_status();
  std::chrono::milliseconds delay{100};
  std::thread worker;
  int recover_calls = 0;

  RecoverResult recover() {
    std::lock_guard<std::mutex> l(m);
    ++recover_calls;
    if (!reply.accepted)
      return reply;
    st.state = JointLimitsState::kRecovering;
    worker = std::thread([this] {
      std::this_thread::sleep_for(delay);
      std::lock_guard<std::mutex> l2(m);
      const uint64_t n = st.recoveries_done + 1;
      st = after;
      st.recoveries_done = n;
    });
    return reply;
  }
  JointLimitsStatus status() {
    std::lock_guard<std::mutex> l(m);
    return st;
  }
  ~FakeSup() {
    if (worker.joinable())
      worker.join();
  }
};

struct Rig {
  FakeSup sup;
  std::atomic<bool> stop{false};
  rclcpp::Node::SharedPtr node, client_node;
  std::unique_ptr<kinova_gen3_ros2::JointLimitsServer> server;
  rclcpp::executors::MultiThreadedExecutor ex;
  std::thread spin;

  explicit Rig(const std::string &name) {
    node = std::make_shared<rclcpp::Node>(name);
    client_node = std::make_shared<rclcpp::Node>(name + "_client");
    server = std::make_unique<kinova_gen3_ros2::JointLimitsServer>(
        node, [this] { return sup.recover(); }, [this] { return sup.status(); },
        stop);
    ex.add_node(node);
    spin = std::thread([this] { ex.spin(); });
  }
  std::shared_ptr<Trigger::Response> recover() {
    auto client = client_node->create_client<Trigger>("recover_joint_limits");
    if (!client->wait_for_service(5s)) {
      ADD_FAILURE() << "recover_joint_limits never appeared";
      return nullptr;
    }
    auto fut = client->async_send_request(std::make_shared<Trigger::Request>());
    if (rclcpp::spin_until_future_complete(client_node, fut, 15s) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      ADD_FAILURE() << "no response within 15 s";
      return nullptr;
    }
    return fut.get();
  }
  ~Rig() {
    stop.store(true);
    ex.cancel();
    if (spin.joinable())
      spin.join();
  }
};

std::string value(const diagnostic_updater::DiagnosticStatusWrapper &d,
                  const std::string &key) {
  for (const auto &kv : d.values)
    if (kv.key == key)
      return kv.value;
  return "<missing>";
}
} // namespace

class JointLimitsServerTest : public ::testing::Test {
protected:
  void SetUp() override {
    if (!rclcpp::ok())
      rclcpp::init(0, nullptr);
  }
};

TEST(JointLimitsDiagnostics, EachStateMapsToItsLevel) {
  diagnostic_updater::DiagnosticStatusWrapper within, out, rec;
  kinova_gen3_ros2::joint_limits_diagnostics(within_status(), within);
  EXPECT_EQ(within.level, DiagnosticStatus::OK);
  EXPECT_EQ(within.message, "within limits");
  EXPECT_EQ(value(within, "state"), "within");

  const JointLimitsStatus o = out_status();
  kinova_gen3_ros2::joint_limits_diagnostics(o, out);
  EXPECT_EQ(out.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(out.message, o.message);
  EXPECT_EQ(value(out, "state"), "out_of_limits");
  EXPECT_EQ(value(out, "overshoot_rad"),
            "[0.000, 0.000, 0.000, -0.104, 0.000, 0.000, 0.000]");

  JointLimitsStatus r = within_status();
  r.state = JointLimitsState::kRecovering;
  r.to_go[3] = 0.06;
  r.message = "recovering: joint 4, 0.06 rad to go";
  r.recoveries_done = 2;
  kinova_gen3_ros2::joint_limits_diagnostics(r, rec);
  EXPECT_EQ(rec.level, DiagnosticStatus::WARN);
  EXPECT_EQ(rec.message, "recovering: joint 4, 0.06 rad to go");
  EXPECT_EQ(value(rec, "to_go_rad"),
            "[0.000, 0.000, 0.000, 0.060, 0.000, 0.000, 0.000]");
  EXPECT_EQ(value(rec, "recoveries_done"), "2");
}

// Unchecked (the link is down, or this run's feedback has not been read yet):
// the fields are the previous run's, whatever they say.
TEST(JointLimitsDiagnostics, UncheckedIsStaleWhateverTheOldStateSays) {
  JointLimitsStatus was_within; // checked = false
  JointLimitsStatus was_out = out_status();
  was_out.checked = false;
  JointLimitsStatus was_recovering = within_status();
  was_recovering.checked = false;
  was_recovering.state = JointLimitsState::kRecovering;
  was_recovering.message = "recovering: joint 4, 0.06 rad to go";

  for (const JointLimitsStatus &s : {was_within, was_out, was_recovering}) {
    diagnostic_updater::DiagnosticStatusWrapper d;
    kinova_gen3_ros2::joint_limits_diagnostics(s, d);
    EXPECT_EQ(d.level, DiagnosticStatus::STALE);
    EXPECT_EQ(d.message, "waiting for arm feedback; limits not checked");
    EXPECT_EQ(value(d, "state"), "unchecked");
  }
}

TEST_F(JointLimitsServerTest, RefusalIsRepliedVerbatim) {
  Rig r("jl_refused");
  r.sup.reply = {false, "e-stop engaged"};
  const auto res = r.recover();
  ASSERT_TRUE(res);
  EXPECT_FALSE(res->success);
  EXPECT_EQ(res->message, "e-stop engaged");
}

// Before a run's first feedback the driver refuses, and that is the reply.
TEST_F(JointLimitsServerTest, UncheckedRefusalIsTheDrivers) {
  Rig r("jl_unchecked_refused");
  r.sup.st.checked = false;
  r.sup.reply = {false, kinova::interface::kNoFeedbackRefusal};
  const auto res = r.recover();
  ASSERT_TRUE(res);
  EXPECT_FALSE(res->success);
  EXPECT_EQ(res->message, "waiting for arm feedback; try again");
}

// The recovery ended, but the link dropped: "within" is then the old run's
// value and must not be reported as the outcome.
TEST_F(JointLimitsServerTest, UncheckedAfterRecoveryIsNotSuccess) {
  Rig r("jl_unchecked_after");
  r.sup.after = JointLimitsStatus{}; // state within, checked false
  const auto res = r.recover();
  ASSERT_TRUE(res);
  EXPECT_FALSE(res->success);
  EXPECT_EQ(res->message, "waiting for arm feedback; try again");
}

TEST_F(JointLimitsServerTest, AcceptedWaitsForTheOutcome) {
  Rig r("jl_ok");
  r.sup.after = within_status();
  const auto t0 = std::chrono::steady_clock::now();
  const auto res = r.recover();
  ASSERT_TRUE(res);
  EXPECT_TRUE(res->success) << res->message;
  EXPECT_EQ(res->message, "within limits");
  EXPECT_GE(std::chrono::steady_clock::now() - t0, 100ms) << "replied early";
  EXPECT_EQ(r.sup.recover_calls, 1);
}

TEST_F(JointLimitsServerTest, StillOutAfterRecoveryFails) {
  Rig r("jl_still_out");
  r.sup.after = out_status();
  r.sup.after.overshoot[3] = -0.05;
  r.sup.after.message =
      "joint 4 is 0.050 rad past its lower limit; call /recover_joint_limits";
  const auto res = r.recover();
  ASSERT_TRUE(res);
  EXPECT_FALSE(res->success);
  EXPECT_EQ(res->message, r.sup.after.message);
}

TEST_F(JointLimitsServerTest, DiagnosticsTaskIsPublished) {
  Rig r("jl_diag_task");
  DiagnosticStatus got;
  bool seen = false;
  std::mutex m;
  auto sub =
      r.client_node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/diagnostics", rclcpp::QoS(10).reliable(),
          [&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr a) {
            for (const auto &s : a->status)
              if (s.name.find("Joint limits") != std::string::npos) {
                std::lock_guard<std::mutex> l(m);
                got = s;
                seen = true;
              }
          });
  for (int i = 0; i < 150 && !seen; ++i)
    rclcpp::spin_some(r.client_node), std::this_thread::sleep_for(20ms);
  ASSERT_TRUE(seen);
  EXPECT_EQ(got.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(got.message, out_status().message);
  EXPECT_EQ(got.hardware_id, "kinova_gen3");
}
