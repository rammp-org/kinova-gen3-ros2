// StabilizationServer: the world-state poll against a fake orchestrator, the
// parameter, and the diagnostics task, with the real tick thread running the
// Stabilizer over a real Arbiter and a recording downstream.
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "kinova_gen3_ros2/stabilization_server.h"
#include "kinova_lowlevel/interface/arbiter.h"
#include "fake_stabilizer_downstream.h"
#include "spin_thread.h"
using namespace std::chrono_literals;
using namespace kinova::interface;
using kinova_gen3_ros2::ControlEnded;
using kinova_gen3_ros2::parse_holding;
using kinova_gen3_ros2::StabilizationServer;
using kinova_gen3_ros2::Stabilizer;
using kinova_gen3_ros2::StabilizerPhase;

TEST(ParseHolding, NullIsNotHeld) {
  EXPECT_EQ(parse_holding(R"({"gripper": {"holding": null}, "version": 3})"),
            false);
}
TEST(ParseHolding, AnyObjectIsHeld) {
  EXPECT_EQ(parse_holding(R"({"gripper": {"holding": "cup_1"}})"), true);
  EXPECT_EQ(parse_holding(R"({"gripper": {"holding": {"id": "lid"}}})"), true);
}
TEST(ParseHolding, MissingKeysAreNotHeld) {
  EXPECT_EQ(parse_holding(R"({"doors": {}})"), false);
  EXPECT_EQ(parse_holding(R"({"gripper": {}})"), false);
  EXPECT_EQ(parse_holding(R"({"gripper": "cup"})"), false);
}
TEST(ParseHolding, GarbageIsUnparseable) {
  EXPECT_EQ(parse_holding("not json"), std::nullopt);
  EXPECT_EQ(parse_holding("[1, 2]"), std::nullopt);
  EXPECT_EQ(parse_holding(""), std::nullopt);
}

namespace {
using GetWorldState = rammp_orchestrator_interfaces::srv::GetWorldState;

class StabilizationServerTest : public ::testing::Test {
protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("stabilization_server_test");
    kinova_gen3_ros2::StabilizerPorts p{
        arb_,
        arb_,
        down_,
        [this](const std::string &id) -> std::optional<GrantResult> {
          const auto s = arb_.status();
          if (s.owned || s.estopped)
            return std::nullopt;
          const auto r = arb_.grant(id);
          retained_ = r.token;
          return r;
        },
        [this](const Token &t) {
          if (!arb_.status().owned || t != retained_)
            return false;
          arb_.revoke();
          return true;
        },
        [this](const Token &t, const std::function<void()> &f) {
          if (!arb_.status().owned || t != retained_)
            return false;
          f();
          return true;
        },
        [] { return true; },
        [](kinova::JointFeedback &fb) {
          fb.base_imu.accel = Eigen::Vector3d(0, 0, -9.81);
          fb.base_imu.valid = true;
          return true;
        },
        nullptr};
    stab_ = std::make_unique<Stabilizer>(p, Eigen::Matrix3d::Identity());
    server_ = std::make_unique<StabilizationServer>(node_, *stab_);
    ex_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
    ex_->add_node(node_);
  }
  void TearDown() override {
    server_->stop();
    ex_.reset();
    orchestrator_.reset();
    server_.reset();
    node_.reset();
    rclcpp::shutdown();
  }
  // A fake /rammp_orchestrator/get_world_state answering with `json()`.
  void serve(std::function<std::string()> json) {
    orchestrator_ = node_->create_service<GetWorldState>(
        kinova_gen3_ros2::kWorldStateService,
        [json](const std::shared_ptr<GetWorldState::Request>,
               std::shared_ptr<GetWorldState::Response> r) {
          r->snapshot_json = json();
        });
  }
  // A normal /release_control, as ArbitrationServer reports it.
  void release_normally() {
    retained_ = arb_.grant("orchestrator").token;
    arb_.revoke();
    server_->notify_control_ended(ControlEnded::kReleased);
  }
  bool wait_for(std::function<bool()> p, std::chrono::milliseconds d) {
    const auto end = std::chrono::steady_clock::now() + d;
    while (std::chrono::steady_clock::now() < end) {
      if (p())
        return true;
      std::this_thread::sleep_for(20ms);
    }
    return p();
  }

  FakeStabilizerDownstream down_;
  Arbiter arb_{down_, down_, down_, ArbitrationMode::kDisabled, 7};
  Token retained_{};
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<Stabilizer> stab_;
  std::unique_ptr<StabilizationServer> server_;
  rclcpp::Service<GetWorldState>::SharedPtr orchestrator_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> ex_;
};
} // namespace

TEST_F(StabilizationServerTest, NoOrchestratorStaysOff) {
  server_->start();
  SpinThread spin(*ex_);
  release_normally();
  std::this_thread::sleep_for(2s);
  EXPECT_EQ(stab_->report().detail,
            "idle: no world state (orchestrator not answering)");
  EXPECT_FALSE(arb_.status().owned);
}

TEST_F(StabilizationServerTest, AHeldAnswerAfterAReleaseStartsIt) {
  std::atomic<bool> holding{true};
  serve([&holding] {
    return holding ? std::string(R"({"gripper": {"holding": "cup_1"}})")
                   : std::string(R"({"gripper": {"holding": null}})");
  });
  server_->start();
  SpinThread spin(*ex_);
  // Held, but nobody released: it waits.
  ASSERT_TRUE(wait_for(
      [&] { return stab_->report().phase == StabilizerPhase::kWaiting; }, 3s));
  release_normally(); // asks for an answer at once, not in up to a second
  ASSERT_TRUE(wait_for([&] { return stab_->report().holds_arm; }, 900ms));
  EXPECT_EQ(arb_.status().owner_id, Stabilizer::kOwnerId);
  // The object is put down: it eases out and lets go.
  holding = false;
  EXPECT_TRUE(wait_for([&] { return !arb_.status().owned; }, 3s));
}

TEST_F(StabilizationServerTest, TheParameterTurnsItOff) {
  serve([] { return std::string(R"({"gripper": {"holding": "cup_1"}})"); });
  server_->start();
  SpinThread spin(*ex_);
  node_->set_parameter(rclcpp::Parameter("stabilize_when_holding", false));
  ASSERT_TRUE(wait_for(
      [&] { return stab_->report().phase == StabilizerPhase::kOff; }, 1s));
  release_normally();
  std::this_thread::sleep_for(1500ms);
  EXPECT_FALSE(arb_.status().owned);
  const auto r = node_->set_parameter(
      rclcpp::Parameter("stabilize_when_holding", std::string("yes")));
  EXPECT_FALSE(r.successful);
}

TEST_F(StabilizationServerTest, DiagnosticsSayItHoldsTheArm) {
  serve([] { return std::string(R"({"gripper": {"holding": "cup_1"}})"); });
  std::mutex m;
  std::optional<diagnostic_msgs::msg::DiagnosticStatus> seen;
  auto sub = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10,
      [&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr a) {
        for (const auto &s : a->status)
          if (s.name.find("Stabilization") != std::string::npos) {
            std::lock_guard<std::mutex> l(m);
            seen = s;
          }
      });
  server_->start();
  SpinThread spin(*ex_);
  ASSERT_TRUE(wait_for(
      [&] { return stab_->report().phase == StabilizerPhase::kWaiting; }, 3s));
  release_normally();
  ASSERT_TRUE(wait_for([&] { return stab_->report().holds_arm; }, 2s));
  ASSERT_TRUE(wait_for(
      [&] {
        std::lock_guard<std::mutex> l(m);
        return seen && seen->message.find("holds the arm") != std::string::npos;
      },
      4s));
  std::lock_guard<std::mutex> l(m);
  EXPECT_EQ(seen->level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_NE(seen->message.find("stabilizing (tilt"), std::string::npos);
}
