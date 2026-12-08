#include "kinova_gen3_ros2/joint_limits_server.h"

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"

namespace kinova_gen3_ros2 {
using kinova::interface::JointLimitsState;

namespace {
std::string join3(const kinova::JointVec &v) {
  std::string s;
  char b[32];
  for (int i = 0; i < kinova::kNumJoints; ++i) {
    std::snprintf(b, sizeof b, "%s%.3f", i ? ", " : "", v[i]);
    s += b;
  }
  return "[" + s + "]";
}

// What a recovery's reply says of where it ended. Unchecked: the state is the
// previous run's, so the driver's own "no measurement" answer stands in.
std::string outcome(const kinova::interface::JointLimitsStatus &s) {
  if (!s.checked)
    return kinova::interface::kNoFeedbackRefusal;
  return s.state == JointLimitsState::kWithin ? "within limits" : s.message;
}
} // namespace

JointLimitsServer::JointLimitsServer(
    rclcpp::Node::SharedPtr node,
    std::function<kinova::interface::RecoverResult()> recover,
    std::function<Status()> status, const std::atomic<bool> &stop)
    : node_(std::move(node)), recover_(std::move(recover)),
      status_(std::move(status)), stop_(stop) {
  recover_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
  recover_srv_ = node_->create_service<Trigger>(
      "recover_joint_limits",
      std::bind(&JointLimitsServer::on_recover, this, std::placeholders::_1,
                std::placeholders::_2),
      rmw_qos_profile_services_default, recover_group_);
  updater_ = std::make_unique<diagnostic_updater::Updater>(node_);
  updater_->setHardwareID("kinova_gen3");
  updater_->add("Joint limits", this, &JointLimitsServer::diagnostics);
}

void joint_limits_diagnostics(
    const kinova::interface::JointLimitsStatus &s,
    diagnostic_updater::DiagnosticStatusWrapper &stat) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  if (!s.checked) {
    // The state below is from before the link went down or this run started:
    // not a reading of the arm, so neither OK nor a fault to act on.
    stat.summary(DiagnosticStatus::STALE,
                 "waiting for arm feedback; limits not checked");
  } else {
    switch (s.state) {
    case JointLimitsState::kWithin:
      stat.summary(DiagnosticStatus::OK, "within limits");
      break;
    case JointLimitsState::kRecovering:
      stat.summary(DiagnosticStatus::WARN, s.message);
      break;
    case JointLimitsState::kOutOfLimits:
      stat.summary(DiagnosticStatus::ERROR, s.message);
      break;
    }
  }
  stat.add("state",
           s.checked ? kinova::interface::to_string(s.state) : "unchecked");
  stat.add("overshoot_rad", join3(s.overshoot));
  stat.add("to_go_rad", join3(s.to_go));
  stat.add("recoveries_done", s.recoveries_done);
}

void JointLimitsServer::diagnostics(
    diagnostic_updater::DiagnosticStatusWrapper &stat) {
  const Status s = status_();
  joint_limits_diagnostics(s, stat);
  // Goals refused while out of limits are a plain reject (GoalResponse carries
  // no message), so the reason is logged here, once per change.
  if (s.checked != last_checked_ || (s.checked && s.state != last_state_)) {
    if (!s.checked)
      RCLCPP_INFO(node_->get_logger(),
                  "joint limits: waiting for arm feedback");
    else if (s.state == JointLimitsState::kWithin)
      RCLCPP_INFO(node_->get_logger(), "joint limits: within limits");
    else
      RCLCPP_WARN(node_->get_logger(), "joint limits: %s", s.message.c_str());
    last_checked_ = s.checked;
    last_state_ = s.state;
  }
}

void JointLimitsServer::on_recover(const std::shared_ptr<Trigger::Request>,
                                   std::shared_ptr<Trigger::Response> res) {
  const uint64_t before = status_().recoveries_done;
  const kinova::interface::RecoverResult r = recover_();
  if (!r.accepted) {
    res->success = false;
    res->message = r.message;
    RCLCPP_INFO(node_->get_logger(), "/recover_joint_limits: %s",
                res->message.c_str());
    return;
  }
  const auto deadline = std::chrono::steady_clock::now() + kRecoverWait;
  Status s = status_();
  while (s.recoveries_done == before && !stop_.load() &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    s = status_();
  }
  // `within` counts only as a reading of this run: if the link dropped
  // meanwhile, it is what the previous run last saw.
  res->success = s.recoveries_done != before && s.checked &&
                 s.state == JointLimitsState::kWithin;
  if (s.recoveries_done == before && stop_.load())
    res->message = "stopping";
  else if (s.recoveries_done == before)
    res->message = "recovery requested; no outcome within " +
                   std::to_string(kRecoverWait.count()) +
                   " s: " + (s.checked ? s.message : outcome(s));
  else
    res->message = outcome(s);
  RCLCPP_INFO(node_->get_logger(), "/recover_joint_limits: %s",
              res->message.c_str());
}
} // namespace kinova_gen3_ros2
