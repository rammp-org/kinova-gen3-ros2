// kinova_gen3_ros2/src/stabilization_server.cpp
#include "kinova_gen3_ros2/stabilization_server.h"
#include <chrono>
#include <json/json.h>
#include <sstream>
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
namespace kinova_gen3_ros2 {

std::optional<bool> parse_holding(const std::string &snapshot_json) {
  Json::CharReaderBuilder b;
  Json::Value root;
  std::string err;
  std::istringstream in(snapshot_json);
  if (!Json::parseFromStream(b, in, &root, &err) || !root.isObject())
    return std::nullopt;
  const Json::Value &g = root["gripper"];
  return g.isObject() && g.isMember("holding") && !g["holding"].isNull();
}

double stabilizer_now_s() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

StabilizationServer::StabilizationServer(rclcpp::Node::SharedPtr node,
                                         Stabilizer &stab)
    : node_(std::move(node)), stab_(stab) {
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description =
      "Stabilize a held object (from the orchestrator's world state) while "
      "nobody has control of the arm. Turning it off ends a session.";
  stab_.set_enabled(
      node_->declare_parameter("stabilize_when_holding", true, d));
  param_cb_ = node_->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &ps) {
        rcl_interfaces::msg::SetParametersResult r;
        r.successful = true;
        for (const auto &p : ps)
          if (p.get_name() == "stabilize_when_holding") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
              r.successful = false;
              r.reason = "stabilize_when_holding must be a bool";
            } else {
              stab_.set_enabled(p.as_bool());
            }
          }
        return r;
      });

  group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
  client_ = node_->create_client<GetWorldState>(
      kWorldStateService, rmw_qos_profile_services_default, group_);
  poll_timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(100), [this] { poll(); }, group_);

  updater_ = std::make_unique<diagnostic_updater::Updater>(node_);
  updater_->setHardwareID("kinova_gen3");
  updater_->add("Stabilization", this, &StabilizationServer::diagnostics);
}

StabilizationServer::~StabilizationServer() { stop(); }

void StabilizationServer::start() {
  thread_ = std::thread([this] {
    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<clock::duration>(
        std::chrono::duration<double>(kTickPeriodS));
    auto next = clock::now();
    while (!stop_.load()) {
      stab_.tick(stabilizer_now_s());
      next += period;
      const auto now = clock::now();
      if (next < now) // fell behind (an open's mode settle): do not burst
        next = now;
      std::this_thread::sleep_until(next);
    }
  });
}

void StabilizationServer::stop() {
  stop_.store(true);
  if (thread_.joinable())
    thread_.join();
}

void StabilizationServer::notify_control_ended(ControlEnded e) {
  stab_.on_control_ended(e, stabilizer_now_s());
  if (e == ControlEnded::kReleased)
    poll_now_.store(true);
}

void StabilizationServer::poll() {
  const double now = stabilizer_now_s();
  if (!client_->service_is_ready()) {
    if (in_flight_)
      client_->prune_pending_requests();
    in_flight_ = false;
    stab_.on_world_state_lost(now);
    return;
  }
  if (in_flight_) {
    if (now - sent_at_ < kAnswerTimeoutS)
      return;
    in_flight_ = false; // given up on: a late answer is ignored by seq
    client_->prune_pending_requests();
    stab_.on_world_state_lost(sent_at_);
  }
  if (!poll_now_.exchange(false) && now - sent_at_ < kPollPeriodS)
    return;
  const uint64_t seq = ++seq_;
  const double sent = now;
  sent_at_ = now;
  in_flight_ = true;
  client_->async_send_request(
      std::make_shared<GetWorldState::Request>(),
      [this, seq, sent](rclcpp::Client<GetWorldState>::SharedFuture f) {
        if (seq != seq_)
          return;
        in_flight_ = false;
        const auto held = parse_holding(f.get()->snapshot_json);
        if (!held) {
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
                               "stabilization: %s returned an unparseable "
                               "world state; treating it as nothing held",
                               kWorldStateService);
          stab_.on_world_state_lost(sent);
          return;
        }
        stab_.on_world_state(*held, sent);
      });
}

void StabilizationServer::diagnostics(
    diagnostic_updater::DiagnosticStatusWrapper &stat) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  const StabilizerReport r = stab_.report();
  std::string summary = r.detail;
  if (r.holds_arm)
    summary += "; holds the arm: other commands are refused until it lets go";
  const bool warn =
      r.at_limit || (!r.imu_valid && r.phase != StabilizerPhase::kOff);
  if (r.at_limit)
    summary += "; at the tilt limit";
  if (!r.imu_valid && r.phase != StabilizerPhase::kOff)
    summary += "; base IMU invalid";
  stat.summary(warn ? DiagnosticStatus::WARN : DiagnosticStatus::OK, summary);
  stat.add("holds_arm", r.holds_arm);
  stat.add("tilt_deg", r.tilt_deg);
  stat.add("at_limit", r.at_limit);
  stat.add("imu_valid", r.imu_valid);
  stat.add("last_stop",
           r.last_stop.empty() ? std::string("(none)") : r.last_stop);
}
} // namespace kinova_gen3_ros2
