#pragma once
#include <cmath>
#include <optional>
#include <string>
#include "rammp_arm_interfaces/action/go_to_ee_pose.hpp"
#include "kinova_gen3_ros2/planned_move_server.h"
namespace kinova_gen3_ros2 {

// Hosts GoToEEPose: validate -> cuRobo plan_to_pose -> feed the planned
// trajectory into the shared CommandSink seam (same path as
// ExecuteJointTrajectory) -> settle. The lifecycle lives in PlannedMoveServer;
// only the frame checks and the planner call are specific to this action.
class GoToEEPoseServer
    : public PlannedMoveServer<rammp_arm_interfaces::action::GoToEEPose> {
public:
  using Action = rammp_arm_interfaces::action::GoToEEPose;

  GoToEEPoseServer(rclcpp::Node::SharedPtr node, GoalRouter &router,
                   CuroboPlanClient &planner,
                   rclcpp::CallbackGroup::SharedPtr cb_group,
                   std::vector<std::string> arm_joint_names)
      : PlannedMoveServer<Action>(node, "go_to_ee_pose", router, planner,
                                  cb_group, std::move(arm_joint_names)) {}

protected:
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
};

} // namespace kinova_gen3_ros2
