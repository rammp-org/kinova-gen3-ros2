#pragma once
// The ROS face of core's joint-limit recovery (driver
// docs/guide/fault-recovery.md): /recover_joint_limits and the "Joint limits"
// /diagnostics entry. Holds only two callables onto the Supervisor, so it is
// testable without one.
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "kinova_lowlevel/interface/joint_limits.h"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace kinova_gen3_ros2 {

class JointLimitsServer {
public:
  using Trigger = std_srvs::srv::Trigger;
  using Status = kinova::interface::JointLimitsStatus;

  // `recover` is Supervisor::recover_joint_limits, `status` Supervisor::
  // joint_limits_status. `stop` ends a wait early at shutdown.
  JointLimitsServer(rclcpp::Node::SharedPtr node,
                    std::function<kinova::interface::RecoverResult()> recover,
                    std::function<Status()> status,
                    const std::atomic<bool> &stop);

private:
  void on_recover(const std::shared_ptr<Trigger::Request>,
                  std::shared_ptr<Trigger::Response>);
  void diagnostics(diagnostic_updater::DiagnosticStatusWrapper &stat);

  rclcpp::Node::SharedPtr node_;
  std::function<kinova::interface::RecoverResult()> recover_;
  std::function<Status()> status_;
  const std::atomic<bool> &stop_;
  // Its own group, like /clear_faults: the reply waits for the motion, and must
  // not block /estop or cancels on the default group.
  rclcpp::CallbackGroup::SharedPtr recover_group_;
  rclcpp::Service<Trigger>::SharedPtr recover_srv_;
  std::unique_ptr<diagnostic_updater::Updater> updater_;
  // What the last diagnostics pass saw (the state, or unchecked), so each
  // change is logged once. A run starts unchecked.
  bool last_checked_ = false;
  kinova::interface::JointLimitsState last_state_ =
      kinova::interface::JointLimitsState::kWithin;
};

// OK "within limits"; WARN while recovering; ERROR while out of limits. The
// message is the driver's. Keys: state, overshoot_rad, to_go_rad,
// recoveries_done.
//
// STALE "waiting for arm feedback; limits not checked", state `unchecked`,
// while the status is unchecked: the link is down, or this run's feedback has
// not been read yet. The other keys are then the previous run's, and never OK.
void joint_limits_diagnostics(
    const kinova::interface::JointLimitsStatus &s,
    diagnostic_updater::DiagnosticStatusWrapper &stat);

// How long /recover_joint_limits waits for the motion to end. A recovery runs
// at 0.1 rad/s peak, so 30 s covers well over a radian.
inline constexpr std::chrono::seconds kRecoverWait{30};
} // namespace kinova_gen3_ros2
