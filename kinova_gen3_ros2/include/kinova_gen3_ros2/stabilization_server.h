// kinova_gen3_ros2/include/kinova_gen3_ros2/stabilization_server.h
#pragma once
#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "rammp_orchestrator_interfaces/srv/get_world_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "kinova_gen3_ros2/stabilizer.h"
namespace kinova_gen3_ros2 {

inline constexpr char kWorldStateService[] =
    "/rammp_orchestrator/get_world_state";

// Pure. Whether the orchestrator's World State snapshot says the gripper holds
// something: gripper.holding present and not null (any object). nullopt when
// the JSON does not parse to an object.
std::optional<bool> parse_holding(const std::string &snapshot_json);

// Seconds on the one clock every stabilizer input is stamped with.
double stabilizer_now_s();

// The ROS face of the Stabilizer: the stabilize_when_holding parameter, the
// world-state poll, the "Stabilization" diagnostics task, and the 200 Hz
// thread that ticks it. Holds a Stabilizer& and nothing else from the node.
//
// The poll is asynchronous: about once a second (and at once after a normal
// /release_control), never more than one request in flight. No service, an
// unparseable answer, or none within 3 s, and held is false.
class StabilizationServer {
public:
  using GetWorldState = rammp_orchestrator_interfaces::srv::GetWorldState;
  static constexpr double kPollPeriodS = 1.0;
  static constexpr double kAnswerTimeoutS = 3.0;
  static constexpr double kTickPeriodS = 0.005;

  StabilizationServer(rclcpp::Node::SharedPtr node, Stabilizer &stab);
  ~StabilizationServer(); // stop()s

  void start(); // spawns the tick thread
  void stop();  // joins it; idempotent
  // ArbitrationServer's ControlEnded listener. Any thread.
  void notify_control_ended(ControlEnded e);

private:
  void poll();
  void diagnostics(diagnostic_updater::DiagnosticStatusWrapper &stat);

  rclcpp::Node::SharedPtr node_;
  Stabilizer &stab_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Client<GetWorldState>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  std::unique_ptr<diagnostic_updater::Updater> updater_;
  // Poll state: touched only by poll() and the response callback, both in
  // group_ (mutually exclusive).
  bool in_flight_ = false;
  uint64_t seq_ = 0;
  double sent_at_ = -1e9;
  std::atomic<bool> poll_now_{false};
  std::atomic<bool> stop_{false};
  std::thread thread_;
};
} // namespace kinova_gen3_ros2
