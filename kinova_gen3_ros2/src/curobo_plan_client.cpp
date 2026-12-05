#include "kinova_gen3_ros2/curobo_plan_client.h"
#include <chrono>
#include <mutex>
#include <stdexcept>
#include <string>
namespace kinova_gen3_ros2 {
namespace {

// Only joint-space plans carry a joint-space goal to miss.
double mismatch_of(const CuroboPlanClient::PlanToPose::Result &) { return 0.0; }
double mismatch_of(const CuroboPlanClient::PlanToJoints::Result &r) {
  return r.goal_mismatch_rad;
}
double mismatch_of(const CuroboPlanClient::Blend::Result &) { return 0.0; }

// Arm contract -> planner contract. Modes are mapped BY NAME, never by
// assigning the raw integer: the two enumerations are independent contracts
// that happen to agree today, and a silent renumbering on either side would
// otherwise turn LEVEL into FIXED without a compile error.
uint8_t to_planner(uint8_t hold) {
  using Arm = rammp_arm_interfaces::action::GoToEEPose::Goal;
  using Planner = CuroboPlanClient::PlanToPose::Goal;
  switch (hold) {
  case Arm::HOLD_NONE:
    return Planner::HOLD_NONE;
  case Arm::HOLD_LEVEL:
    return Planner::HOLD_LEVEL;
  case Arm::HOLD_FIXED:
    return Planner::HOLD_FIXED;
  default:
    throw std::invalid_argument("unknown orientation hold mode " +
                                std::to_string(hold));
  }
}

// As to_planner(), for a joint-space plan: GoToPreset's holds to
// PlanToJoints's. Neither defines HOLD_FIXED, so it (and anything else) is
// refused.
uint8_t to_planner_joints(uint8_t hold) {
  using Arm = rammp_arm_interfaces::action::GoToPreset::Goal;
  using Planner = CuroboPlanClient::PlanToJoints::Goal;
  switch (hold) {
  case Arm::HOLD_NONE:
    return Planner::HOLD_NONE;
  case Arm::HOLD_LEVEL:
    return Planner::HOLD_LEVEL;
  default:
    throw std::invalid_argument("unknown orientation hold mode " +
                                std::to_string(hold));
  }
}

// Shared dispatch for every plan action. Only the goal type differs; the
// exactly-once contract, the type-erased cancel and the result mapping are
// identical, so they live here once rather than being duplicated per action.
template <typename ActionT>
void dispatch_plan(typename rclcpp_action::Client<ActionT>::SharedPtr client,
                   const typename ActionT::Goal &goal, std::mutex &m,
                   std::function<void()> &active_cancel,
                   CuroboPlanClient::FeedbackCb on_fb,
                   CuroboPlanClient::DoneCb on_done) {
  using GH = rclcpp_action::ClientGoalHandle<ActionT>;
  // Guarantee on_done fires exactly once across the goal-response / result
  // paths.
  auto once = std::make_shared<std::once_flag>();
  auto fire = [once, on_done](CuroboPlanClient::Outcome o) {
    std::call_once(*once, [&] { on_done(std::move(o)); });
  };

  if (!client->wait_for_action_server(std::chrono::milliseconds(200))) {
    fire({false, "cuRobo action server unavailable", {}, 0.0});
    return;
  }

  typename rclcpp_action::Client<ActionT>::SendGoalOptions opts;
  opts.goal_response_callback = [fire, client, &m,
                                 &active_cancel](typename GH::SharedPtr gh) {
    if (!gh) {
      fire({false, "cuRobo rejected plan goal", {}, 0.0});
      return;
    }
    std::lock_guard<std::mutex> l(m);
    active_cancel = [client, gh] { client->async_cancel_goal(gh); };
  };
  opts.feedback_callback =
      [on_fb](typename GH::SharedPtr,
              const std::shared_ptr<const typename ActionT::Feedback> fb) {
        if (on_fb)
          on_fb(fb->state);
      };
  opts.result_callback =
      [fire, &m, &active_cancel](const typename GH::WrappedResult &wr) {
        {
          std::lock_guard<std::mutex> l(m);
          active_cancel = nullptr;
        }
        CuroboPlanClient::Outcome o;
        if (wr.code == rclcpp_action::ResultCode::SUCCEEDED && wr.result &&
            wr.result->success) {
          o.ok = true;
          o.message = wr.result->message;
          o.trajectory = wr.result->trajectory;
          o.goal_mismatch_rad = mismatch_of(*wr.result);
        } else {
          o.ok = false;
          o.message = (wr.result && !wr.result->message.empty())
                          ? wr.result->message
                          : "cuRobo plan failed";
        }
        fire(std::move(o));
      };
  client->async_send_goal(goal, opts);
}

} // namespace

CuroboPlanClient::CuroboPlanClient(rclcpp::Node::SharedPtr node,
                                   rclcpp::CallbackGroup::SharedPtr cb_group,
                                   std::string action_name,
                                   std::string joints_action_name,
                                   std::string blend_action_name)
    : node_(node) {
  client_ =
      rclcpp_action::create_client<PlanToPose>(node_, action_name, cb_group);
  client_joints_ = rclcpp_action::create_client<PlanToJoints>(
      node_, joints_action_name, cb_group);
  client_blend_ =
      rclcpp_action::create_client<Blend>(node_, blend_action_name, cb_group);
}

void CuroboPlanClient::plan(const geometry_msgs::msg::Pose &target,
                            const std::vector<double> &start_joints,
                            FeedbackCb on_fb, DoneCb on_done) {
  plan(target, start_joints,
       rammp_arm_interfaces::action::GoToEEPose::Goal::HOLD_NONE,
       std::move(on_fb), std::move(on_done));
}

void CuroboPlanClient::plan(const geometry_msgs::msg::Pose &target,
                            const std::vector<double> &start_joints,
                            uint8_t hold, FeedbackCb on_fb, DoneCb on_done) {
  plan(target, start_joints, hold, {}, std::move(on_fb), std::move(on_done));
}

void CuroboPlanClient::plan(const geometry_msgs::msg::Pose &target,
                            const std::vector<double> &start_joints,
                            uint8_t hold,
                            const std::vector<double> &preferred_joints,
                            FeedbackCb on_fb, DoneCb on_done) {
  PlanToPose::Goal goal;
  goal.target = target;
  goal.start_joints = start_joints; // plan from where the arm actually is
  goal.preferred_joints = preferred_joints;
  try {
    goal.hold = to_planner(hold);
  } catch (const std::invalid_argument &e) {
    // An unknown mode must not become a silently different constraint -- and
    // in particular must not become "no hold", which would execute an
    // unconstrained move for a caller who asked for a held one.
    on_done({false, e.what(), {}, 0.0});
    return;
  }
  dispatch_plan<PlanToPose>(client_, goal, m_, active_cancel_, std::move(on_fb),
                            std::move(on_done));
}

void CuroboPlanClient::plan_to_joints(const std::vector<double> &target_joints,
                                      const std::vector<double> &start_joints,
                                      uint8_t hold, FeedbackCb on_fb,
                                      DoneCb on_done) {
  PlanToJoints::Goal goal;
  goal.target_joints = target_joints;
  goal.start_joints = start_joints; // plan from where the arm actually is
  try {
    goal.hold = to_planner_joints(hold);
  } catch (const std::invalid_argument &e) {
    on_done({false, e.what(), {}, 0.0}); // as plan(): never a silent HOLD_NONE
    return;
  }
  dispatch_plan<PlanToJoints>(client_joints_, goal, m_, active_cancel_,
                              std::move(on_fb), std::move(on_done));
}

void CuroboPlanClient::blend(
    const std::vector<trajectory_msgs::msg::JointTrajectory> &legs,
    const std::vector<double> &blend_radius,
    const std::vector<double> &speed_scale, const std::vector<uint8_t> &hold,
    const std::vector<geometry_msgs::msg::Quaternion> &hold_orientation,
    FeedbackCb on_fb, DoneCb on_done) {
  Blend::Goal goal;
  goal.legs = legs;
  goal.blend_radius = blend_radius;
  goal.speed_scale = speed_scale;
  goal.hold_orientation = hold_orientation;
  try {
    for (const uint8_t h : hold)
      goal.hold.push_back(to_planner(h));
  } catch (const std::invalid_argument &e) {
    on_done({false, e.what(), {}, 0.0}); // as plan(): never a silent HOLD_NONE
    return;
  }
  dispatch_plan<Blend>(client_blend_, goal, m_, active_cancel_,
                       std::move(on_fb), std::move(on_done));
}

void CuroboPlanClient::cancel() {
  std::function<void()> c;
  {
    std::lock_guard<std::mutex> l(m_);
    c = active_cancel_;
  }
  if (c)
    c();
}
} // namespace kinova_gen3_ros2
