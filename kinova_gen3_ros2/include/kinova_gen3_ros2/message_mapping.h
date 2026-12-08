#pragma once
#include "rammp_arm_interfaces/action/execute_joint_trajectory.hpp"
#include "rammp_arm_interfaces/action/go_to_ee_pose.hpp"
#include "rammp_arm_interfaces/msg/impedance_gains.hpp"
#include "rammp_arm_interfaces/msg/gripper_setpoint.hpp"
#include "rammp_arm_interfaces/msg/gripper_state.hpp"
#include "kinova_lowlevel/interface/joint_limits.h"
#include "kinova_lowlevel/interface/value_types.h"
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include "trajectory_msgs/msg/joint_trajectory.hpp"
namespace kinova_gen3_ros2 {
using ExecuteJointTrajectory =
    rammp_arm_interfaces::action::ExecuteJointTrajectory;
using GoToEEPose = rammp_arm_interfaces::action::GoToEEPose;
kinova::interface::TrajectoryGoal
to_trajectory_goal(const ExecuteJointTrajectory::Goal &g);

// 1 => kImpedance, anything else => kPosition. Total on purpose -- callers
// refuse an unknown byte via mode_gains_rejection BEFORE mapping, so this
// never has to invent a meaning for one.
kinova::interface::ControlModeKind to_control_mode(uint8_t m);

// ImpedanceGains message -> core's ImpedanceGains. The default message (profile
// PROFILE_SESSION_DEFAULT) maps to kSessionDefault with NO custom read; the
// custom fields are copied iff profile == PROFILE_CUSTOM. (The old shape set
// has_gains with the message's zero-filled numbers on every impedance goal,
// so "I didn't say" arrived as "zero stiffness".)
kinova::interface::ImpedanceGains
to_impedance_gains(const rammp_arm_interfaces::msg::ImpedanceGains &m);

// Why this (control_mode, gains) pair is unacceptable, or nullopt. Mirrors
// the driver's accept-time checks -- unknown bytes, gains on a non-impedance
// command, custom gains out of bounds -- so the reason reaches the node log /
// service response (the driver's GoalResponse carries no message). For a
// streaming open, pass 1 for an impedance controller and 0 otherwise.
std::optional<std::string>
mode_gains_rejection(uint8_t control_mode,
                     const rammp_arm_interfaces::msg::ImpedanceGains &g);

// Why joint names `got` cannot be mapped onto the arm, or nullopt.
// to_trajectory_goal maps positions and tolerances by INDEX, so `got` must be
// exactly `arm`: the model's arm joints in chain order. Any other list, an
// empty one included, is refused rather than remapped, because a sender in
// another order has a configuration error (#11).
std::optional<std::string>
joint_names_rejection(const std::vector<std::string> &got,
                      const std::vector<std::string> &arm);

// joint_names_rejection over a whole goal: the trajectory's joint_names, and
// the names on path_tolerance / goal_tolerance when given (empty still means
// "guard disabled").
std::optional<std::string>
goal_joint_names_rejection(const ExecuteJointTrajectory::Goal &g,
                           const std::vector<std::string> &arm);
ExecuteJointTrajectory::Feedback
to_feedback_msg(const kinova::interface::GoalId &id,
                const kinova::interface::TrajectoryFeedback &fb);
ExecuteJointTrajectory::Result
to_result_msg(const kinova::interface::TrajectoryResult &r);

// The planner-output overload (GoTo* servers). control_mode/gains default to
// today's behaviour: a stiff position execution under the session default.
kinova::interface::TrajectoryGoal
to_trajectory_goal(const trajectory_msgs::msg::JointTrajectory &traj,
                   double speed_scale = 1.0,
                   kinova::interface::ControlModeKind control_mode =
                       kinova::interface::ControlModeKind::kPosition,
                   const kinova::interface::ImpedanceGains &gains = {});

// Why this speed_scale is unacceptable, or nullopt if it is fine. The driver
// refuses the same range but its GoalResponse carries no message, so the
// reason is produced here. Callers log it server-side: an action rejection has
// no payload, so the client sees a bare rejection (see kinova-gen3-ros2#39).
std::optional<std::string> speed_scale_rejection(double s);

// Why new work is refused while a contact stop is latched, or nullopt when it
// is not. The driver refuses the same, but a GoalResponse carries no message.
std::optional<std::string>
contact_rejection(const kinova::interface::ContactState &s);

// Why new work is refused while a joint is past its limit (or the recovery is
// running), or nullopt when every joint is within. The driver's own message.
// Also nullopt while the status is unchecked (the link is down, or this run's
// feedback has not been read): its fields are then the previous run's. The
// driver refuses new work itself until it has checked, so nothing is admitted
// by this; only the reason is the driver's to give.
std::optional<std::string>
limits_rejection(const kinova::interface::JointLimitsStatus &s);

// Why a GoToEEPose target in `frame_id` is unacceptable, or nullopt. Goals are
// in arm_mount: gravity-aligned on level ground, origin at the arm's base.
// base_link gets a message of its own: on a tilted mount it is not arm_mount.
std::optional<std::string> ee_pose_frame_rejection(const std::string &frame_id);

// Why a successful POSE plan cannot be executed, or nullopt. A pose goal is in
// arm_mount, and the planner states the frame it planned in on the trajectory's
// header.frame_id, which must say arm_mount. Any other frame is refused,
// including an empty one from a planner that does not stamp it.
std::optional<std::string>
pose_plan_frame_rejection(const std::string &plan_frame);
GoToEEPose::Feedback
to_goto_feedback_msg(const kinova::interface::TrajectoryFeedback &fb);
GoToEEPose::Result
to_goto_result_msg(const kinova::interface::TrajectoryResult &r);

// robotiq_85_left_knuckle_joint's URDF upper limit. The gripper's ONE actuated
// DOF; robot_state_publisher derives the five mimics from it (verified
// 2026-09-03).
inline constexpr double kKnuckleUpperRad = 0.8;

// Core reports 0 (open) .. 1 (closed); sensor_msgs/JointState wants radians.
double gripper_to_knuckle_rad(float normalized);

kinova::interface::GripperSetpoint
to_gripper_setpoint(const rammp_arm_interfaces::msg::GripperSetpoint &m);
rammp_arm_interfaces::msg::GripperState
to_gripper_state_msg(const kinova::interface::GripperState &g);
} // namespace kinova_gen3_ros2
