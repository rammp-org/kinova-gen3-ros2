#pragma once
#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include "rammp_arm_interfaces/action/go_to_ee_pose.hpp"
#include "kinova_gen3_ros2/planned_move_server.h"
#include "kinova_lowlevel/cartesian_types.h"
namespace kinova_gen3_ros2 {

// The link a GoToEEPose target is the pose of: the planner's ee_link. Not the
// node's ee_frame, which is the flange by default.
inline constexpr char kToolFrame[] = "arm_tool_frame";

// Hosts GoToEEPose: validate -> cuRobo plan_to_pose -> feed the planned
// trajectory into the shared CommandSink seam (same path as
// ExecuteJointTrajectory) -> settle. The lifecycle lives in PlannedMoveServer;
// only the frame checks and the planner call are specific to this action.
class GoToEEPoseServer
    : public PlannedMoveServer<rammp_arm_interfaces::action::GoToEEPose> {
public:
  using Action = rammp_arm_interfaces::action::GoToEEPose;
  // The pose of kToolFrame in arm_mount with the arm at joints `q`. Called
  // from the server's callback group, possibly from several threads at once.
  using ToolPoseFn = std::function<kinova::Pose(const std::vector<double> &q)>;

  // Without `tool_pose` the server cannot tell where the tool is, and plans
  // every goal.
  GoToEEPoseServer(rclcpp::Node::SharedPtr node, GoalRouter &router,
                   CuroboPlanClient &planner,
                   rclcpp::CallbackGroup::SharedPtr cb_group,
                   std::vector<std::string> arm_joint_names,
                   ToolPoseFn tool_pose = {})
      : PlannedMoveServer<Action>(node, "go_to_ee_pose", router, planner,
                                  cb_group, std::move(arm_joint_names)),
        tool_pose_(std::move(tool_pose)) {}

protected:
  // How close the tool must be to a goal's pose to count as already there
  // (#98): 2 mm and 0.01 rad (0.6 deg). Starting values, to sit just above
  // where the tool comes to rest after a GoToEEPose.
  static constexpr double kAtPoseTolM = 0.002;
  static constexpr double kAtPoseTolRad = 0.01;

  // The tool at the goal's pose, whatever the joints and the goal's other
  // fields: orientation_hold constrains a motion and there is none to make,
  // and preferred_joints chooses among ways to reach a pose the tool has
  // already reached.
  bool already_there(const Action::Goal &goal,
                     const std::vector<double> &q) override {
    if (!tool_pose_)
      return false;
    const auto &t = goal.target.pose;
    Eigen::Quaterniond R(t.orientation.w, t.orientation.x, t.orientation.y,
                         t.orientation.z);
    // Zero, non-finite, or too large or small to normalise: it names no
    // orientation to compare. Left for the planner to refuse.
    if (!std::isnormal(R.squaredNorm()))
      return false;
    R.normalize();
    const kinova::Pose tool = tool_pose_(q);
    const Eigen::Vector3d p(t.position.x, t.position.y, t.position.z);
    // angularDistance reads q and -q as the one rotation they are.
    return (tool.p - p).norm() <= kAtPoseTolM &&
           tool.R.angularDistance(R) <= kAtPoseTolRad;
  }

  std::optional<std::string>
  check_plan(const CuroboPlanClient::Outcome &outcome) override {
    if (auto why =
            pose_plan_frame_rejection(outcome.trajectory.header.frame_id))
      return "GoToEEPose: " + *why;
    return std::nullopt;
  }

  std::optional<std::string> validate(const Action::Goal &goal) override {
    if (auto why = ee_pose_frame_rejection(goal.target.header.frame_id))
      return "GoToEEPose: " + *why;
    if (auto why = speed_scale_rejection(goal.speed_scale))
      return "GoToEEPose: " + *why;
    // Reject an unknown mode HERE rather than letting it reach the planner.
    // Defaulting it to HOLD_NONE would run an unconstrained move for a caller
    // who asked for a held one, which is worse than refusing because it looks
    // like success. (CuroboPlanClient refuses it too -- this is the earlier of
    // the two gates, so the client gets a goal rejection instead of a failed
    // result.)
    switch (goal.orientation_hold) {
    case Action::Goal::HOLD_NONE:
    case Action::Goal::HOLD_LEVEL:
    case Action::Goal::HOLD_FIXED:
      break;
    default:
      return "GoToEEPose: unknown orientation_hold " +
             std::to_string(goal.orientation_hold) +
             " (expected HOLD_NONE=" + std::to_string(Action::Goal::HOLD_NONE) +
             ", HOLD_LEVEL=" + std::to_string(Action::Goal::HOLD_LEVEL) +
             " or HOLD_FIXED=" + std::to_string(Action::Goal::HOLD_FIXED) + ")";
    }
    // Empty is no preference. Anything else must be a whole, finite arm
    // configuration: the planner would seed IK from a NaN or a partial one.
    const auto &pref = goal.preferred_joints;
    if (!pref.empty() && pref.size() != static_cast<size_t>(kinova::kNumJoints))
      return "GoToEEPose: preferred_joints has " + std::to_string(pref.size()) +
             " values (expected 0 for no preference, or " +
             std::to_string(kinova::kNumJoints) + ")";
    for (size_t i = 0; i < pref.size(); ++i)
      if (!std::isfinite(pref[i]))
        return "GoToEEPose: preferred_joints[" + std::to_string(i) +
               "] is not finite";
    return std::nullopt;
  }

  void start_plan(const Action::Goal &goal, CuroboPlanClient::FeedbackCb on_fb,
                  CuroboPlanClient::DoneCb on_done) override {
    planner_.plan(goal.target.pose, this->start_config(), goal.orientation_hold,
                  goal.preferred_joints, std::move(on_fb), std::move(on_done));
  }

private:
  ToolPoseFn tool_pose_;
};

} // namespace kinova_gen3_ros2
