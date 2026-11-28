// kinova_gen3_ros2/src/stabilizer.cpp
#include "kinova_gen3_ros2/stabilizer.h"
#include <algorithm>
#include <cstdio>
namespace kinova_gen3_ros2 {
using namespace kinova::interface;

namespace {
constexpr double kNominalDt = 0.005; // first tick, and the cap after a stall
constexpr double kMaxDt = 0.05;
constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;

std::string tilt_text(double deg) {
  char b[48];
  std::snprintf(b, sizeof b, "stabilizing (tilt %.1f deg)", deg);
  return b;
}
} // namespace

Stabilizer::Stabilizer(StabilizerPorts ports,
                       const Eigen::Matrix3d &R_mount_base,
                       StabilizerLawConfig cfg)
    : ports_(std::move(ports)), law_(R_mount_base, cfg) {}

void Stabilizer::set_enabled(bool on) {
  std::lock_guard<std::mutex> l(m_);
  in_.enabled = on;
}

void Stabilizer::on_control_ended(ControlEnded e, double now_s) {
  std::lock_guard<std::mutex> l(m_);
  disarm_locked();
  if (e == ControlEnded::kReleased) {
    in_.pending_arm = true;
    in_.released_at = now_s;
  }
}

void Stabilizer::on_world_state(bool held, double requested_at_s) {
  std::lock_guard<std::mutex> l(m_);
  in_.world_ok = true;
  in_.held = held;
  // Only an answer to a request sent after the release decides the release:
  // a late answer to an earlier poll must not cancel it.
  const bool fresh = requested_at_s > in_.released_at;
  if (!held) {
    in_.armed = false;
    if (fresh)
      in_.pending_arm = false;
  } else if (in_.pending_arm && fresh) {
    in_.armed = true;
    in_.pending_arm = false;
  }
}

void Stabilizer::on_world_state_lost(double requested_at_s) {
  std::lock_guard<std::mutex> l(m_);
  in_.world_ok = false;
  in_.held = false;
  in_.armed = false;
  // As for an answer: a poll sent before the release (timing out now) does not
  // decide it; no service at all since the release does.
  if (requested_at_s > in_.released_at)
    in_.pending_arm = false;
}

void Stabilizer::disarm() {
  std::lock_guard<std::mutex> l(m_);
  disarm_locked();
}

StabilizerReport Stabilizer::report() const {
  std::lock_guard<std::mutex> l(m_);
  return report_;
}

void Stabilizer::restore_profile() {
  if (!profile_changed_)
    return;
  profile_changed_ = false;
  // Only if what is active is still what we set: someone who took the arm and
  // chose their own profile keeps it.
  if (ports_.sup.on_query_contact().profile != ContactProfile::kLoose)
    return;
  ContactThresholdsRequest r;
  r.profile = prev_contact_.profile;
  r.custom = prev_contact_.status.theta; // read iff kCustom
  r.token = token_;
  ports_.sup.on_set_contact_thresholds(r);
}

bool Stabilizer::start_session(double now_s, std::string &why) {
  const auto g = ports_.acquire_if_free(kOwnerId);
  if (!g) {
    why = "the arm was taken before the stabilizer could";
    return false;
  }
  token_ = g->token;
  generation_ = g->generation;
  // The momentum observer does not model the chair's acceleration, so loosen
  // detection while holding the arm (detection stays on).
  prev_contact_ = ports_.sup.on_query_contact();
  if (prev_contact_.enabled &&
      prev_contact_.profile != ContactProfile::kLoose) {
    ContactThresholdsRequest r;
    r.profile = ContactProfile::kLoose;
    r.token = token_;
    if (!ports_.sup.on_set_contact_thresholds(r).accepted) {
      ports_.release_if_owner(token_);
      why = "the loose contact profile was refused";
      return false;
    }
    profile_changed_ = true;
  }
  StreamOpenRequest o;
  o.kind = SetpointKind::kEePose;
  o.control_mode = ControlModeKind::kImpedance;
  o.timeout_s = kStreamTimeoutS;
  o.token = token_;
  // Through the ownership guard: a seizure between the grant and here must not
  // leave a stream open for a non-owner (any token is admitted when disabled).
  StreamOpenResult res{false, 0, "the arm was taken before the stream opened"};
  ports_.as_owner(token_, [&] { res = ports_.stream.on_stream_open(o); });
  if (!res.accepted) {
    restore_profile();
    ports_.release_if_owner(token_);
    why = "stream refused: " + res.message;
    return false;
  }
  const kinova::Pose ee = ports_.sup.on_query_state().ee_pose;
  law_.start(ee);
  last_target_ = ee;
  in_session_ = true;
  easing_ = false;
  last_tick_ = now_s;
  say("stabilization started: holding the arm (ee_pose_impedance)");
  return true;
}

void Stabilizer::abort_session(const std::string &why) {
  in_session_ = easing_ = false;
  law_.stop();
  // No close: every abort cause (a seizure, a revoke, an e-stop, the link
  // dropping, a contact stop, core's own teardown) has already closed the
  // stream in core. And in arbitration_mode disabled the Arbiter admits any
  // token, so a close sent now could end the NEW owner's stream.
  restore_profile();
  ports_.release_if_owner(token_);
  disarm();
  {
    std::lock_guard<std::mutex> l(m_);
    report_.last_stop = why;
  }
  say("stabilization stopped: " + why);
}

void Stabilizer::finish_session(const std::string &why) {
  in_session_ = easing_ = false;
  law_.stop();
  StreamCloseRequest c;
  c.token = token_;
  ports_.as_owner(token_, [&] { ports_.stream.on_stream_close(c); });
  restore_profile();
  ports_.release_if_owner(token_);
  // Our own release must not re-arm it, and nothing does: disarm.
  disarm();
  {
    std::lock_guard<std::mutex> l(m_);
    report_.last_stop = why;
  }
  say("stabilization ended: " + why);
}

void Stabilizer::tick(double now_s) {
  double dt = last_tick_ < 0.0 ? kNominalDt : now_s - last_tick_;
  dt = std::clamp(dt, 1e-4, kMaxDt);
  last_tick_ = now_s;

  kinova::JointFeedback fb;
  const bool have_fb = ports_.feedback(fb);
  const bool imu_ok = have_fb && fb.base_imu.valid &&
                      law_.observe(fb.base_imu.accel, fb.base_imu.gyro, dt);
  const ArbitrationStatus st = ports_.arb.status();
  const bool link = ports_.link_running();
  const bool latched = ports_.sup.on_query_contact().status.phase ==
                       kinova::ContactPhase::kLatched;
  const bool stream_open = ports_.stream.on_query_stream().open;
  // Arm at rest: in arbitration_mode disabled an unowned goal can be running,
  // and taking the arm would halt it.
  const bool still = fb.qd.cwiseAbs().maxCoeff() < kStillQd;
  Inputs in;
  {
    std::lock_guard<std::mutex> l(m_);
    // An e-stop disarms too, here and not only by its event: a release
    // delivered after the e-stop's event must not survive the stop.
    if (!link || latched || st.estopped)
      disarm_locked();
    if (in_.pending_arm && now_s - in_.released_at > kArmWindowS)
      in_.pending_arm = false;
    in = in_;
  }

  if (in_session_) {
    std::string why;
    if (st.estopped)
      why = "e-stop engaged";
    else if (!st.owned || st.generation != generation_)
      why = st.owned ? "'" + st.owner_id + "' took the arm" : "control revoked";
    else if (!link)
      why = "arm link not running";
    else if (latched)
      why = "contact stop";
    else if (!stream_open)
      why = "the driver closed the stream";
    if (!why.empty()) {
      abort_session(why);
    } else {
      if (!easing_) {
        std::string lapse;
        if (!in.enabled)
          lapse = "stabilize_when_holding set false";
        else if (!in.world_ok)
          lapse = "world state lost";
        else if (!in.held)
          lapse = "nothing held";
        else if (!imu_ok)
          lapse = "base IMU invalid";
        else if (!in.armed)
          lapse = "disarmed";
        if (!lapse.empty()) {
          easing_ = true;
          ease_until_ = now_s + kEaseOutS;
          ease_why_ = lapse;
        } else {
          last_target_ = law_.step(dt);
        }
      }
      PoseSetpoint sp;
      sp.pose = last_target_;
      sp.token = token_;
      if (!ports_.as_owner(token_, [&] { ports_.stream.on_setpoint_pose(sp); }))
        abort_session("the arm was taken");
      else if (easing_ && now_s >= ease_until_)
        finish_session(ease_why_);
    }
  }

  std::string start_why;
  if (!in_session_) {
    { // a session that ended this tick disarmed it: do not act on the old copy
      std::lock_guard<std::mutex> l(m_);
      in = in_;
    }
    // Why it is not running, most fundamental first.
    StabilizerPhase phase = StabilizerPhase::kWaiting;
    std::string detail;
    if (!in.enabled) {
      phase = StabilizerPhase::kOff;
      detail = "off: stabilize_when_holding is false";
    } else if (!in.world_ok) {
      phase = StabilizerPhase::kIdle;
      detail = "idle: no world state (orchestrator not answering)";
    } else if (!in.held) {
      phase = StabilizerPhase::kIdle;
      detail = "idle: nothing held";
    } else if (st.estopped) {
      detail = "waiting: e-stop engaged";
    } else if (!link) {
      detail = "waiting: arm link not running";
    } else if (latched) {
      detail = "waiting: contact stop latched";
    } else if (st.owned) {
      detail = "waiting: '" + st.owner_id + "' has the arm";
    } else if (stream_open) {
      detail = "waiting: a stream is open";
    } else if (!still) {
      detail = "waiting: the arm is moving";
    } else if (!imu_ok) {
      detail = "waiting: base IMU invalid";
    } else if (!in.armed) {
      detail = "waiting: armed by the next /release_control";
    } else if (!start_session(now_s, start_why)) {
      disarm();
      detail = "waiting: " + start_why + "; armed by the next /release_control";
    }
    if (!in_session_) {
      std::lock_guard<std::mutex> l(m_);
      report_.phase = phase;
      report_.detail = detail;
      report_.tilt_deg = 0.0;
      report_.at_limit = false;
      report_.imu_valid = imu_ok;
      report_.holds_arm = false;
      if (!start_why.empty())
        report_.last_stop = start_why;
      return;
    }
  }
  std::lock_guard<std::mutex> l(m_);
  report_.phase =
      easing_ ? StabilizerPhase::kEasingOut : StabilizerPhase::kStabilizing;
  report_.tilt_deg = law_.tilt_rad() * kRad2Deg;
  report_.detail =
      easing_ ? "letting go: " + ease_why_ : tilt_text(report_.tilt_deg);
  report_.at_limit = law_.at_limit();
  report_.imu_valid = imu_ok;
  report_.holds_arm = true;
}
} // namespace kinova_gen3_ros2
