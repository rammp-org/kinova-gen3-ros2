// kinova_gen3_ros2/include/kinova_gen3_ros2/arbitration_server.h
#pragma once
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "rammp_common_interfaces/msg/control_status.hpp"
#include "rammp_common_interfaces/msg/e_stop.hpp"
#include "rammp_common_interfaces/srv/acquire_control.hpp"
#include "rammp_common_interfaces/srv/release_control.hpp"
#include "rammp_common_interfaces/srv/revoke_control.hpp"
#include "kinova_gen3_ros2/control_ended.h"
#include "kinova_lowlevel/interface/ports.h"
namespace kinova_gen3_ros2 {

// The ROS face of core's ArbitrationSink: ownership services, the broadcast
// e-stop, /control_status and the REP 107 /diagnostics contribution.
//
// It holds an ArbitrationSink& and NOTHING else from core -- no Supervisor, no
// ControlMode, no Dynamics -- so it is unit-testable against a fake with no
// robot, no URDF and no threads. That is the same reason the Arbiter itself is
// a decorator rather than part of the Supervisor.
class ArbitrationServer {
public:
  using AcquireControl = rammp_common_interfaces::srv::AcquireControl;
  using ReleaseControl = rammp_common_interfaces::srv::ReleaseControl;
  using RevokeControl = rammp_common_interfaces::srv::RevokeControl;
  using EStop = rammp_common_interfaces::msg::EStop;
  using ControlStatus = rammp_common_interfaces::msg::ControlStatus;

  ArbitrationServer(rclcpp::Node::SharedPtr node,
                    kinova::interface::ArbitrationSink &arb,
                    const std::string &hardware_id);

  // Publish only if the arbiter's status differs from what was last sent.
  // Called by every mutating handler (so ownership changes are immediate) and
  // by a 10 Hz timer (so externally-caused changes such as rejected_count are
  // not missed).
  void publish_status_if_changed();

  // In-process ownership for the node's own held-object stabilizer. Both run
  // under the same lock as the /acquire_control, /release_control and
  // /revoke_control handlers, so neither can interleave with them: the
  // stabilizer never takes an arm someone was just granted, and never releases
  // one someone just seized.
  //
  // Grant to `owner_id` only if nobody owns the arm and it is not e-stopped.
  // The token is retained exactly as on_acquire retains one. nullopt: refused.
  std::optional<kinova::interface::GrantResult>
  acquire_if_free(const std::string &owner_id);
  // Revoke only if `token` is still the retained one (nobody seized since).
  // Fires no ControlEnded: this is the stabilizer letting go, which must not
  // re-arm it.
  bool release_if_owner(const kinova::interface::Token &token);
  // Run f only while `token` is the retained one and the arm is owned, under
  // the same lock: no /acquire_control can land between the check and f. In
  // arbitration_mode disabled the Arbiter admits any token, so this is what
  // keeps the stabilizer's stream calls out of a new owner's session. f runs
  // under own_m_: it must not call back into this server.
  bool as_owner(const kinova::interface::Token &token,
                const std::function<void()> &f);
  // Called (outside every lock here) after a successful /release_control, any
  // /revoke_control, and an e-stop engage. Set once, before spinning.
  void set_control_ended_listener(std::function<void(ControlEnded)> f) {
    control_ended_ = std::move(f);
  }

private:
  void notify(ControlEnded e) {
    if (control_ended_)
      control_ended_(e);
  }

  void on_acquire(const std::shared_ptr<AcquireControl::Request>,
                  std::shared_ptr<AcquireControl::Response>);
  void on_release(const std::shared_ptr<ReleaseControl::Request>,
                  std::shared_ptr<ReleaseControl::Response>);
  void on_revoke(const std::shared_ptr<RevokeControl::Request>,
                 std::shared_ptr<RevokeControl::Response>);
  void on_estop(const EStop::SharedPtr msg);
  void diagnostics(diagnostic_updater::DiagnosticStatusWrapper &stat);
  void forget_token();
  // Caller holds own_m_. Revokes iff `token` is the retained one.
  bool release_locked(const kinova::interface::Token &token);

  rclcpp::Node::SharedPtr node_;
  kinova::interface::ArbitrationSink &arb_;

  rclcpp::Service<AcquireControl>::SharedPtr acquire_srv_;
  rclcpp::Service<ReleaseControl>::SharedPtr release_srv_;
  rclcpp::Service<RevokeControl>::SharedPtr revoke_srv_;
  rclcpp::Subscription<EStop>::SharedPtr estop_sub_;
  rclcpp::Publisher<ControlStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::CallbackGroup::SharedPtr estop_group_;
  std::unique_ptr<diagnostic_updater::Updater> updater_;

  std::mutex m_;
  // Serializes the ownership handlers with acquire_if_free/release_if_owner.
  // Never taken by on_estop: an e-stop waits for nothing (grant() refuses
  // while e-stopped anyway).
  std::mutex own_m_;
  std::function<void(ControlEnded)> control_ended_;
  kinova::interface::Token
      retained_token_{}; // the token granted; see on_release
  bool have_retained_ = false;
  std::optional<ControlStatus> last_published_;
  // Sources whose newest state is ENGAGED. The arm is stopped while this is
  // non-empty. Touched only by on_estop, which runs alone in estop_group_, so
  // it needs no lock.
  std::set<std::string> engaged_sources_;
};
} // namespace kinova_gen3_ros2
