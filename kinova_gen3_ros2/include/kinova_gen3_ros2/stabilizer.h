// kinova_gen3_ros2/include/kinova_gen3_ros2/stabilizer.h
#pragma once
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include "kinova_gen3_ros2/control_ended.h"
#include "kinova_gen3_ros2/stabilizer_law.h"
#include "kinova_lowlevel/interface/ports.h"
#include "kinova_lowlevel/joint_types.h"
namespace kinova_gen3_ros2 {

// What the stabilizer reaches in the node. References are the core's own
// ports, so a test wires a real Arbiter over a recording downstream.
struct StabilizerPorts {
  kinova::interface::ArbitrationSink &arb; // status() only
  kinova::interface::StreamSink &stream;   // the Arbiter: open, close, poses
  // The Supervisor, ungated: on_query_state, and the contact profile set and
  // restore. Ungated because a restore after someone seized the arm cannot
  // carry their token.
  kinova::interface::CommandSink &sup;
  // ArbitrationServer::acquire_if_free / release_if_owner.
  std::function<std::optional<kinova::interface::GrantResult>(
      const std::string &)>
      acquire_if_free;
  std::function<bool(const kinova::interface::Token &)> release_if_owner;
  // ArbitrationServer::as_owner: run f only while `token` still owns the arm,
  // atomically against the ownership services. Every stream call goes here.
  std::function<bool(const kinova::interface::Token &,
                     const std::function<void()> &)>
      as_owner;
  std::function<bool()> link_running;
  std::function<bool(kinova::JointFeedback &)> feedback; // the Seqlock
  std::function<void(const std::string &)> log;          // optional, INFO
};

enum class StabilizerPhase { kOff, kIdle, kWaiting, kStabilizing, kEasingOut };

struct StabilizerReport {
  StabilizerPhase phase = StabilizerPhase::kIdle;
  std::string detail;    // "idle: nothing held", "waiting: ...", ...
  std::string last_stop; // why the last session ended, "" if none yet
  double tilt_deg = 0.0;
  bool at_limit = false;
  bool imu_valid = false;
  bool holds_arm = false; // a session is open: other commands are refused
};

// Held-object stabilization (design 2026-11-28): while something is held and
// nobody has the arm, take it, open an ee_pose_impedance stream and run
// StabilizerLaw; let go the moment anyone else takes it.
//
// Arming: only a normal /release_control arms it, and only once a world-state
// answer REQUESTED AFTER that release says something is held. A revoke, an
// e-stop, a held=false or missing answer, the link leaving kRunning, a contact
// stop, and construction all disarm it; so does every session end. So it never
// starts on its own after a stop.
//
// Threads: tick() runs on one thread (the 200 Hz loop); the on_* inputs and
// report() may be called from any other. No lock is held across a port call.
class Stabilizer {
public:
  static constexpr char kOwnerId[] = "kinova_gen3_node/stabilizer";
  static constexpr double kEaseOutS = 0.5;
  static constexpr double kStreamTimeoutS = 0.1;
  // A release arms it only if a held answer arrives within this.
  static constexpr double kArmWindowS = 5.0;
  // Every joint slower than this (rad/s) counts as the arm at rest.
  static constexpr double kStillQd = 0.02;

  Stabilizer(StabilizerPorts ports, const Eigen::Matrix3d &R_mount_base,
             StabilizerLawConfig cfg = {});

  void set_enabled(bool on);
  void on_control_ended(ControlEnded e, double now_s);
  // A world-state answer to a request sent at `requested_at_s`.
  void on_world_state(bool held, double requested_at_s);
  // No service (requested_at_s = now), or no answer in time to a request sent
  // at requested_at_s: held is false.
  void on_world_state_lost(double requested_at_s);

  void tick(double now_s);
  StabilizerReport report() const;

private:
  struct Inputs {
    bool enabled = true;
    bool world_ok = false, held = false;
    bool armed = false, pending_arm = false;
    double released_at = 0.0;
  };
  void disarm_locked() {
    in_.armed = false;
    in_.pending_arm = false;
  }
  void disarm();
  bool start_session(double now_s, std::string &why);
  // End without easing (taken, halted): no setpoint is sent from here.
  void abort_session(const std::string &why);
  void finish_session(const std::string &why);
  void restore_profile();
  void say(const std::string &m) {
    if (ports_.log)
      ports_.log(m);
  }

  StabilizerPorts ports_;
  StabilizerLaw law_;
  // Tick thread only.
  bool in_session_ = false, easing_ = false;
  double ease_until_ = 0.0, last_tick_ = -1.0;
  std::string ease_why_;
  kinova::interface::Token token_{};
  uint64_t generation_ = 0;
  bool profile_changed_ = false;
  kinova::interface::ContactState prev_contact_{};
  kinova::Pose last_target_{};
  // Shared.
  mutable std::mutex m_;
  Inputs in_;
  StabilizerReport report_;
};
} // namespace kinova_gen3_ros2
