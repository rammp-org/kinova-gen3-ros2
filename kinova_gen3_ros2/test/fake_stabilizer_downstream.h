#pragma once
#include <gtest/gtest.h>
#include <algorithm>
#include <string>
#include <vector>
#include "kinova_lowlevel/interface/ports.h"

// Stands in for the Supervisor under the stabilizer: records the stream it is
// given (a setpoint lands only while a session is open, as in core), keeps a
// contact profile, closes the session on any halt, and reports a fixed EE
// pose. Not thread-safe: touch it from the tick thread only, or after it stops.
namespace stabilizer_fakes {
using namespace kinova::interface;
struct FakeStabilizerDownstream : public CommandSink,
                                  public StreamSink,
                                  public GripperSink {
  std::vector<std::string> calls;
  std::vector<kinova::Pose> poses;
  bool open = false, accept_open = true;
  ContactState contact{};
  std::vector<ContactProfile> profile_sets;
  kinova::Pose ee;

  FakeStabilizerDownstream() {
    contact.enabled = true;
    ee.p = Eigen::Vector3d(0.45, 0.0, 0.25);
    ee.R = Eigen::Quaterniond(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()));
  }
  size_t count(const std::string &c) const {
    return std::count(calls.begin(), calls.end(), c);
  }
  // CommandSink
  GoalResponse on_trajectory_goal(const TrajectoryGoal &) override {
    return GoalResponse::kAccept;
  }
  void on_trajectory_accepted(const GoalId &, const TrajectoryGoal &) override {
  }
  CancelResponse on_trajectory_cancel(const CancelRequest &) override {
    return CancelResponse::kAccept;
  }
  GainsResult on_set_gains(const GainsRequest &) override { return {}; }
  ArmState on_query_state() override {
    ArmState s;
    s.ee_pose = ee;
    return s;
  }
  ContactThresholdsResult
  on_set_contact_thresholds(const ContactThresholdsRequest &r) override {
    profile_sets.push_back(r.profile);
    contact.profile = r.profile;
    return {true, "", r.profile, {}};
  }
  ContactState on_query_contact() override { return contact; }
  void on_halt(HaltReason) override { // a halt closes any open session
    calls.push_back("halt");
    open = false;
  }
  // StreamSink
  StreamOpenResult on_stream_open(const StreamOpenRequest &r) override {
    calls.push_back("open");
    EXPECT_EQ(r.kind, SetpointKind::kEePose);
    EXPECT_EQ(r.control_mode, ControlModeKind::kImpedance);
    EXPECT_EQ(r.gains.profile, GainsProfile::kSessionDefault);
    if (!accept_open)
      return {false, result_code::kStreamRejected, "refused by fake"};
    open = true;
    return {true, 0, ""};
  }
  void on_stream_close(const StreamCloseRequest &) override {
    calls.push_back("close");
    open = false;
  }
  void on_setpoint_joint_position(const JointSetpoint &) override {}
  void on_setpoint_joint_velocity(const JointSetpoint &) override {}
  void on_setpoint_joint_torque(const JointSetpoint &) override {}
  void on_setpoint_pose(const PoseSetpoint &s) override {
    if (open) // the Supervisor drops a setpoint with no session
      poses.push_back(s.pose);
  }
  void on_setpoint_twist(const TwistSetpoint &) override {}
  StreamStatus on_query_stream() override {
    StreamStatus s;
    s.open = open;
    return s;
  }
  // GripperSink
  void on_gripper_setpoint(const GripperSetpoint &) override {}
  GripperState on_query_gripper() override { return {}; }
};
} // namespace stabilizer_fakes
using stabilizer_fakes::FakeStabilizerDownstream;
