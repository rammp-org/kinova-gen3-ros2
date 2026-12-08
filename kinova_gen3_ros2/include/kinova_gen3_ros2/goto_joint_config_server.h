#pragma once
#include <cmath>
#include <optional>
#include <string>
#include <vector>
#include "rammp_arm_interfaces/action/go_to_joint_config.hpp"
#include "kinova_gen3_ros2/planned_move_server.h"
namespace kinova_gen3_ros2 {

// Hosts GoToJointConfig: move to an explicit 7-joint configuration, planned
// collision-free by cuRobo (plan_to_joints) rather than driven straight there.
// The lifecycle lives in PlannedMoveServer.
class GoToJointConfigServer
    : public PlannedMoveServer<rammp_arm_interfaces::action::GoToJointConfig> {
public:
  using Action = rammp_arm_interfaces::action::GoToJointConfig;

  GoToJointConfigServer(rclcpp::Node::SharedPtr node, GoalRouter &router,
                        CuroboPlanClient &planner,
                        rclcpp::CallbackGroup::SharedPtr cb_group,
                        std::vector<std::string> arm_joint_names)
      : PlannedMoveServer<Action>(node, "go_to_joint_config", router, planner,
                                  cb_group, std::move(arm_joint_names)) {}

protected:
  std::optional<std::string> validate(const Action::Goal &goal) override {
    // speed_scale is the only new field this action carries. orientation_hold
    // is deliberately absent: this plans in joint space, where holding a tool
    // orientation has no meaning.
    if (auto why = speed_scale_rejection(goal.speed_scale))
      return "GoToJointConfig: " + *why;
    // target_joints is float64[7], so the width is type-enforced and cannot be
    // wrong here; finiteness is the guard that actually has work to do. NaN
    // would otherwise reach the planner as a goal it cannot refuse coherently.
    for (size_t i = 0; i < goal.target_joints.size(); ++i)
      if (!std::isfinite(goal.target_joints[i]))
        return "GoToJointConfig: target_joints[" + std::to_string(i) +
               "] is not finite";
    return std::nullopt;
  }

  bool already_there(const Action::Goal &goal,
                     const std::vector<double> &q) override {
    return at_joints(q, std::vector<double>(goal.target_joints.begin(),
                                            goal.target_joints.end()));
  }

  void start_plan(const Action::Goal &goal, CuroboPlanClient::FeedbackCb on_fb,
                  CuroboPlanClient::DoneCb on_done) override {
    planner_.plan_to_joints(std::vector<double>(goal.target_joints.begin(),
                                                goal.target_joints.end()),
                            this->start_config(),
                            CuroboPlanClient::PlanToJoints::Goal::HOLD_NONE,
                            std::move(on_fb), std::move(on_done));
  }
};

} // namespace kinova_gen3_ros2
