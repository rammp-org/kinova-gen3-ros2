#pragma once
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "kinova_gen3_ros2/curobo_plan_client.h"
#include "kinova_gen3_ros2/goal_router.h"
#include "kinova_gen3_ros2/joint_point.h"
#include "kinova_gen3_ros2/message_mapping.h"
#include "kinova_lowlevel/interface/ports.h"
#include "kinova_lowlevel/joint_types.h"
namespace kinova_gen3_ros2 {

namespace detail {
// Whether a goal type has a speed_scale field at all. A goal without one
// executes at 1.0 (execution_speed_scale): GoToEEPoses / GoToJointConfigs,
// whose blend already carries each target's speed. A top-level speed_scale
// must never be added to those goals -- it would apply ON TOP of the per-leg
// speeds -- and both servers static_assert that it is absent.
template <class G, class = void> struct has_speed_scale : std::false_type {};
template <class G>
struct has_speed_scale<G,
                       std::void_t<decltype(std::declval<G &>().speed_scale)>>
    : std::true_type {};
} // namespace detail

// Shared plan -> execute -> settle lifecycle for the high-level "go to a goal"
// actions (GoToEEPose, GoToJointConfig, GoToPreset, and GoToEEPoses /
// GoToJointConfigs through several targets). A concrete server supplies
// only validate() and start_plan(); everything concurrency-critical lives here,
// once.
//
// The invariant this class exists to protect: every goal terminals its
// ServerGoalHandle EXACTLY once - never zero (the client hangs) and never twice
// (rclcpp throws). goals_ is guarded by m_, and no downstream ROS or sink call
// is ever made while holding m_. Each action's Result/Feedback fields are
// identical, so the messages are built inline here rather than per action.
template <class ActionT>
class PlannedMoveServer : public kinova::interface::ActionServerPort {
public:
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;

  PlannedMoveServer(rclcpp::Node::SharedPtr node,
                    const std::string &action_name, GoalRouter &router,
                    CuroboPlanClient &planner,
                    rclcpp::CallbackGroup::SharedPtr cb_group,
                    std::vector<std::string> arm_joint_names)
      : planner_(planner), node_(node), router_(router),
        arm_joint_names_(std::move(arm_joint_names)) {
    using std::placeholders::_1;
    using std::placeholders::_2;
    server_ = rclcpp_action::create_server<ActionT>(
        node_, action_name,
        std::bind(&PlannedMoveServer::handle_goal, this, _1, _2),
        std::bind(&PlannedMoveServer::handle_cancel, this, _1),
        std::bind(&PlannedMoveServer::handle_accepted, this, _1),
        rcl_action_server_get_default_options(), cb_group);
  }
  virtual ~PlannedMoveServer() = default;

  void set_command_sink(kinova::interface::CommandSink *sink) { sink_ = sink; }
  // Supervisor::joint_limits_status: a goal refused while a joint is past its
  // limit says why. Unset: no limits check here.
  void
  set_limits_status(std::function<kinova::interface::JointLimitsStatus()> f) {
    limits_status_ = std::move(f);
  }

  // --- ActionServerPort (execution phase, supervisor sampler thread via
  // router) ---
  void
  publish_feedback(const kinova::interface::GoalId &id,
                   const kinova::interface::TrajectoryFeedback &fb) override {
    std::shared_ptr<GoalHandle> gh;
    {
      std::lock_guard<std::mutex> l(m_);
      auto it = goals_.find(id);
      if (it == goals_.end())
        return;
      gh = it->second.gh;
    }
    auto msg = std::make_shared<typename ActionT::Feedback>();
    msg->phase = "executing";
    msg->fraction_complete = static_cast<float>(fb.fraction_complete);
    msg->actual = vec_to_point(fb.actual);
    gh->publish_feedback(msg);
  }

  void settle(const kinova::interface::GoalId &id,
              const kinova::interface::TrajectoryResult &r) override {
    std::shared_ptr<GoalHandle> gh;
    {
      std::lock_guard<std::mutex> l(m_);
      auto it = goals_.find(id);
      if (it == goals_.end())
        return; // already settled -> never terminal twice
      gh = it->second.gh;
      goals_.erase(it);
    }
    terminal(gh, r.error_code, r.error_string, r.final_error);
  }

protected:
  // The arm's measured configuration, for start_plan() to state in the plan
  // request. This node owns that state -- it is the same source /joint_states
  // is published from -- so the planner never has to source it itself.
  std::vector<double> start_config() const {
    // handle_goal has already refused the goal unless sink_ exists and has a
    // measured state, so there is no empty-vector fallback here -- returning
    // one would silently restore the /joint_states coupling this replaced.
    const kinova::interface::ArmState s = sink_->on_query_state();
    std::vector<double> q(kinova::kNumJoints, 0.0);
    for (int i = 0; i < kinova::kNumJoints; ++i)
      q[i] = s.q[i];
    return q;
  }

  // Everything action-specific. validate() returns a reason to reject (logged
  // server-side only; the client sees a bare rejection, see #39), or nullopt to
  // accept; start_plan() dispatches the appropriate cuRobo plan.
  virtual std::optional<std::string>
  validate(const typename ActionT::Goal &goal) = 0;
  virtual void start_plan(const typename ActionT::Goal &goal,
                          CuroboPlanClient::FeedbackCb on_fb,
                          CuroboPlanClient::DoneCb on_done) = 0;
  // Whether the arm, measured at `q`, is already where `goal` asks it to go.
  // Such a goal is not planned at all -- see handle_accepted. False where
  // only the planner can tell (the multi-target actions).
  virtual bool already_there(const typename ActionT::Goal &,
                             const std::vector<double> & /*q*/) {
    return false;
  }
  // How close, on every joint, the arm must be to a joint-space target to
  // count as already there (#98). 0.01 rad (0.6 deg) is a starting value: it
  // should sit just above the error the arm comes to rest with after a GoTo,
  // which is larger in impedance mode than in position mode.
  static constexpr double kAtGoalTolRad = 0.01;
  // How slow every joint must be for the arm to count as at rest there.
  // 0.05 rad/s (2.9 deg/s) is a starting value: above the velocity a
  // stationary arm reports, below any commanded motion.
  static constexpr double kAtRestRadPerS = 0.05;
  // Whether measured `q` is at the joint-space `target`. The difference is
  // taken modulo 2 pi: the transport reports a continuous joint wrapped into
  // (-pi, pi], while a target may name the same angle unwrapped (home's joint
  // 3 is 3.142, which reads -3.1412). Folding the bounded joints too is
  // harmless: their limits span less than a turn, so no reachable target is
  // 2 pi from the arm.
  static bool at_joints(const std::vector<double> &q,
                        const std::vector<double> &target) {
    if (target.size() != q.size())
      return false;
    for (size_t i = 0; i < q.size(); ++i)
      if (!(std::abs(std::remainder(q[i] - target[i], 2.0 * M_PI)) <=
            kAtGoalTolRad))
        return false;
    return true;
  }
  // A reason a SUCCESSFUL plan must not be executed (settles PLANNING_FAILED),
  // or nullopt. Runs before the plan reaches the supervisor.
  virtual std::optional<std::string>
  check_plan(const CuroboPlanClient::Outcome &) {
    return std::nullopt;
  }
  // Whether `goal` is being canceled, for a start_plan() that plans in several
  // steps to ask between them: planner_.cancel() reaches only the step in
  // flight. `goal` must be the very reference start_plan() was handed; it is
  // matched by address, never read. A goal no longer tracked counts as
  // canceled, so nothing more is planned for it.
  bool canceling(const typename ActionT::Goal &goal) {
    std::shared_ptr<GoalHandle> gh;
    {
      std::lock_guard<std::mutex> l(m_);
      for (const auto &e : goals_)
        if (e.second.gh->get_goal().get() == &goal)
          gh = e.second.gh;
    }
    return !gh || gh->is_canceling(); // the ROS call outside m_
  }

  CuroboPlanClient &planner_; // subclasses call plan() / plan_to_joints()
  rclcpp::Node::SharedPtr node_;

private:
  using GoalId = kinova::interface::GoalId;
  static constexpr double kGotoPathTolRad =
      0.35; // generous; full-speed tracking lag
  // Impedance executes compliantly: tracking error up to the spring leash
  // (0.35 rad on the medium profile, 0.45 on soft) is NORMAL operation -- the
  // spring saturates and the arm yields, which is the point of the mode. A
  // 0.35 rad divergence guard would abort on the first real contact, so the
  // guard sits above the largest profile leash with headroom: it now means
  // "the arm is somewhere the plan never was", not "the arm is complying".
  static constexpr double kGotoPathTolImpedanceRad = 0.60;

  // The speed scale the plan is EXECUTED at: the goal's speed_scale, or 1.0
  // for a goal with none -- GoToEEPoses / GoToJointConfigs, whose speeds are
  // per target and already in the blended trajectory. Chosen at compile time;
  // a speed_scale that is not one number does not compile.
  static double execution_speed_scale(const typename ActionT::Goal &goal) {
    if constexpr (detail::has_speed_scale<typename ActionT::Goal>::value) {
      static_assert(std::is_floating_point_v<decltype(goal.speed_scale)>,
                    "a GoTo goal's speed_scale must be one number");
      return goal.speed_scale;
    } else {
      return 1.0;
    }
  }

  rclcpp_action::GoalResponse
  handle_goal(const rclcpp_action::GoalUUID &,
              std::shared_ptr<const typename ActionT::Goal> goal) {
    if (!sink_)
      return rclcpp_action::GoalResponse::REJECT;
    // Refuse before planning if the arm's configuration is not yet known.
    // Supervisor::pump_loop stores a snapshot only after a SUCCESSFUL feedback
    // read, and a default-constructed ArmState is {q = Zero, stamp_s = 0}.
    // Sending that q as the plan's start state would be indistinguishable from
    // a real measurement, and cuRobo would plan from the fully-extended zero
    // pose.
    if (sink_->on_query_state().stamp_s <= 0.0) {
      RCLCPP_WARN(node_->get_logger(),
                  "rejecting goal: no joint state measured yet -- the arm's "
                  "configuration is unknown, so there is nothing to plan from");
      return rclcpp_action::GoalResponse::REJECT;
    }
    // Shared across all three GoTo actions, so it lives here rather than in
    // each validate(): an unknown control_mode byte, gains on a POSITION
    // goal, or out-of-bounds custom gains are refused with the reason the
    // driver's bare GoalResponse cannot carry.
    if (auto why = mode_gains_rejection(goal->control_mode, goal->gains)) {
      RCLCPP_WARN(node_->get_logger(), "rejecting goal: %s", why->c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    // A contact stop: refused now, not planned and then refused by the
    // driver with no reason.
    if (auto why = contact_rejection(sink_->on_query_contact())) {
      RCLCPP_WARN(node_->get_logger(), "rejecting goal: %s", why->c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    // A joint past its limit: refused now, with the driver's reason.
    if (limits_status_)
      if (auto why = limits_rejection(limits_status_())) {
        RCLCPP_WARN(node_->get_logger(), "rejecting goal: %s", why->c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
    if (auto why = validate(*goal)) { // fail loud
      RCLCPP_WARN(node_->get_logger(), "rejecting goal: %s", why->c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandle> gh) {
    const GoalId id = gh->get_goal_id();
    bool executing = false;
    bool planning = false;
    kinova::interface::Token token{};
    {
      std::lock_guard<std::mutex> l(m_);
      auto it = goals_.find(id);
      if (it != goals_.end()) {
        executing = it->second.executing;
        planning = it->second.planning;
        token = it->second.token;
        it->second.cancel_requested = true;
      }
    }
    if (executing) {
      // Replay the goal's own token: a ROS cancel carries no payload, and a
      // zero token is refused by the Arbiter under kEnforced.
      if (sink_)
        sink_->on_trajectory_cancel(
            {id, token}); // Supervisor -> kPreempted -> settle()
    } else if (planning) {
      // The planner is shared and its cancel() stops whatever plan is in
      // flight, so a goal that has none of its own must not call it. (A goal
      // that has one can still stop another's in a narrow race: #8.)
      planner_.cancel();
    }
    // Otherwise mid-handover: a plan that has come back, or a hold. That is
    // covered by start_execution() re-reading cancel_requested AFTER
    // on_trajectory_accepted, because a cancel delivered before the supervisor
    // owns the goal drains against nothing on its single FIFO inbox.
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(std::shared_ptr<GoalHandle> gh) {
    const GoalId id = gh->get_goal_id();
    {
      std::lock_guard<std::mutex> l(m_);
      goals_[id] = Goal{gh, false, false, gh->get_goal()->token};
    }
    // Already at the goal: there is nothing to plan, and cuRobo answers a
    // start == goal request with a loop out and back (#98). Only the planner
    // is skipped. The supervisor is handed a hold at the measured
    // configuration exactly as it is handed a plan, so such a goal is still
    // refused for a faulted arm, an open stream or a missing token, still
    // preempts a running goal, and still switches the control mode.
    //
    // A hold is for an arm at rest: it pins the arm at this one sample, and an
    // arm moving through the goal on another trajectory would be pulled back
    // to it, so that one is planned for as before. The stamp is checked on
    // this same read because on_query_state answers a failed read with a
    // default state, which must not pass for an arm standing at zero. The
    // speed is compared joint by joint so that a NaN fails it.
    const kinova::interface::ArmState s = sink_->on_query_state();
    if (s.stamp_s > 0.0 && (s.qd.array().abs() <= kAtRestRadPerS).all()) {
      const std::vector<double> q(s.q.data(), s.q.data() + s.q.size());
      if (already_there(*gh->get_goal(), q)) {
        // As on_plan_done does for a plan: a goal canceled by now is not
        // handed over, since the supervisor would preempt for it.
        if (gh->is_canceling()) {
          settle_local(gh, kinova::interface::result_code::kPreempted,
                       "canceled before the hold");
          erase(id);
          return;
        }
        RCLCPP_INFO(node_->get_logger(),
                    "already at the goal: holding, not planning");
        trajectory_msgs::msg::JointTrajectory hold;
        hold.points.resize(1);
        hold.points[0].positions = q;
        start_execution(id, gh, hold);
        return;
      }
    }
    auto planning = std::make_shared<typename ActionT::Feedback>();
    planning->phase = "planning";
    gh->publish_feedback(planning);
    {
      std::lock_guard<std::mutex> l(m_);
      auto it = goals_.find(id);
      if (it != goals_.end())
        it->second.planning = true;
    }

    start_plan(
        *gh->get_goal(),
        [this, id](const std::string &state) {
          std::shared_ptr<GoalHandle> g;
          {
            std::lock_guard<std::mutex> l(m_);
            auto it = goals_.find(id);
            if (it == goals_.end())
              return;
            g = it->second.gh;
          }
          auto f = std::make_shared<typename ActionT::Feedback>();
          f->phase = "planning";
          f->planner_state = state;
          g->publish_feedback(f);
        },
        [this, id](CuroboPlanClient::Outcome o) {
          on_plan_done(id, std::move(o));
        });
  }

  void on_plan_done(GoalId id, CuroboPlanClient::Outcome outcome) {
    using kinova::interface::result_code::kPlanningFailed;
    using kinova::interface::result_code::kPreempted;
    std::shared_ptr<GoalHandle> gh;
    {
      std::lock_guard<std::mutex> l(m_);
      auto it = goals_.find(id);
      if (it == goals_.end())
        return;
      gh = it->second.gh;
      it->second.planning = false;
    }

    if (!outcome.ok) {
      const bool canceled = gh->is_canceling();
      settle_local(gh, canceled ? kPreempted : kPlanningFailed,
                   canceled ? "canceled during planning" : outcome.message);
      erase(id);
      return;
    }
    if (gh->is_canceling()) { // canceled during planning; plan raced ahead and
                              // succeeded
      settle_local(gh, kPreempted, "canceled during planning");
      erase(id);
      return;
    }

    if (auto why = check_plan(outcome)) {
      RCLCPP_ERROR(node_->get_logger(), "%s", why->c_str());
      settle_local(gh, kPlanningFailed, *why);
      erase(id);
      return;
    }

    // Fail loud on malformed planner output rather than let
    // to_trajectory_goal's memory-safety zero-fill silently mis-map a
    // short/empty point onto the arm.
    if (outcome.trajectory.points.empty()) {
      settle_local(gh, kPlanningFailed, "planner returned an empty trajectory");
      erase(id);
      return;
    }
    for (const auto &p : outcome.trajectory.points) {
      if (p.positions.size() != static_cast<size_t>(kinova::kNumJoints)) {
        settle_local(gh, kPlanningFailed,
                     "planner returned malformed trajectory: point has " +
                         std::to_string(p.positions.size()) +
                         " positions, expected " +
                         std::to_string(kinova::kNumJoints));
        erase(id);
        return;
      }
    }
    // Mapped by index, like the width: a planner whose joint order changed
    // (cuRobo's is config-driven) would otherwise drive the wrong joints (#11).
    if (auto why = joint_names_rejection(outcome.trajectory.joint_names,
                                         arm_joint_names_)) {
      const std::string msg =
          "planner returned malformed trajectory: joint_names: " + *why;
      RCLCPP_ERROR(node_->get_logger(), "%s", msg.c_str());
      settle_local(gh, kPlanningFailed, msg);
      erase(id);
      return;
    }

    start_execution(id, gh, outcome.trajectory);
  }

  // Hand `trajectory` to the supervisor as goal `id`'s motion: a plan that
  // passed on_plan_done's checks, or handle_accepted's hold.
  void
  start_execution(const GoalId &id, std::shared_ptr<GoalHandle> gh,
                  const trajectory_msgs::msg::JointTrajectory &trajectory) {
    using kinova::interface::result_code::kContactStop;
    using kinova::interface::result_code::kInvalidGoal;
    // Impedance GoTo = plan with cuRobo exactly as a position GoTo, execute
    // the plan compliantly. Only the execution mode and its gains change.
    kinova::interface::TrajectoryGoal tg =
        to_trajectory_goal(trajectory, execution_speed_scale(*gh->get_goal()),
                           to_control_mode(gh->get_goal()->control_mode),
                           to_impedance_gains(gh->get_goal()->gains));
    tg.path_tolerance = kinova::JointVec::Constant(
        tg.control_mode == kinova::interface::ControlModeKind::kImpedance
            ? kGotoPathTolImpedanceRad
            : kGotoPathTolRad);
    tg.sender_id = gh->get_goal()->sender_id;
    tg.token = gh->get_goal()->token; // the plan inherits the goal's authority

    if (sink_->on_trajectory_goal(tg) !=
        kinova::interface::GoalResponse::kAccept) {
      // A contact stop that latched while the goal was planning: say so, with
      // its own code, rather than a bare invalid goal.
      std::optional<std::string> limits;
      if (limits_status_)
        limits = limits_rejection(limits_status_());
      if (auto why = contact_rejection(sink_->on_query_contact()))
        settle_local(gh, kContactStop, *why);
      else if (limits)
        settle_local(gh, kInvalidGoal, *limits);
      else
        settle_local(gh, kInvalidGoal,
                     "supervisor rejected planned trajectory");
      erase(id);
      return;
    }
    {
      std::lock_guard<std::mutex> l(m_);
      auto it = goals_.find(id);
      if (it != goals_.end())
        it->second.executing = true;
    }
    router_.register_owner(id, *this);
    sink_->on_trajectory_accepted(id, tg);

    // The supervisor now owns the goal. A cancel accepted before this point was
    // ACCEPTed but could not have stopped anything -- either the plan had
    // already finished (planner_.cancel() was a no-op) or the cancel reached
    // the supervisor's FIFO ahead of the goal and drained against no active
    // trajectory. Re-issue it now, when it can actually take effect.
    bool canceled = false;
    kinova::interface::Token cancel_token{};
    {
      std::lock_guard<std::mutex> l(m_);
      auto it = goals_.find(id);
      if (it != goals_.end()) {
        canceled = it->second.cancel_requested;
        cancel_token = it->second.token;
      }
    }
    if (canceled)
      sink_->on_trajectory_cancel({id, cancel_token});
  }

  void settle_local(std::shared_ptr<GoalHandle> gh, int error_code,
                    const std::string &msg) {
    terminal(gh, error_code, msg, kinova::JointVec::Zero());
  }

  // The single place a goal handle is terminated.
  void terminal(std::shared_ptr<GoalHandle> gh, int error_code,
                const std::string &msg, const kinova::JointVec &final_error) {
    auto out = std::make_shared<typename ActionT::Result>();
    out->error_code = error_code;
    out->error_string = msg;
    out->final_error = vec_to_point(final_error);
    // rclcpp_action throws if the goal has already left the state this
    // transition expects, and is_canceling() can flip between the check and the
    // call because handle_cancel ACCEPTs from an executor thread. settle() runs
    // on Supervisor::sampler_loop, which has no handler, so an escaping
    // exception terminates the node with the arm powered and mid-trajectory.
    // Losing a terminal transition is bad; losing the process is worse.
    try {
      if (gh->is_canceling())
        gh->canceled(out);
      else if (error_code == kinova::interface::result_code::kSuccessful)
        gh->succeed(out);
      else
        gh->abort(out);
    } catch (const std::exception &e) {
      RCLCPP_WARN(node_->get_logger(),
                  "goal terminal transition raced a cancel and was dropped: %s",
                  e.what());
    }
  }

  void erase(const GoalId &id) {
    std::lock_guard<std::mutex> l(m_);
    goals_.erase(id);
  }

  GoalRouter &router_;
  // The model's arm joints in chain order: what a plan's joint_names must be.
  std::vector<std::string> arm_joint_names_;
  kinova::interface::CommandSink *sink_ = nullptr;
  std::function<kinova::interface::JointLimitsStatus()> limits_status_;
  typename rclcpp_action::Server<ActionT>::SharedPtr server_;
  // cancel_requested latches a cancel that arrived before the supervisor owned
  // the goal, so start_execution() can re-issue it once the handover is done.
  // token: the goal's arbitration capability, kept so cancel can replay it. A
  // ROS action cancel carries no payload, so a cancel with a zero token would
  // be REFUSED by the Arbiter under kEnforced and the motion would run on.
  // planning: this goal's plan is in flight, so a cancel of it is the
  // planner's to stop.
  struct Goal {
    std::shared_ptr<GoalHandle> gh;
    bool executing = false;
    bool cancel_requested = false;
    kinova::interface::Token token{};
    bool planning = false;
  };
  std::mutex m_;
  std::map<GoalId, Goal> goals_;
};

} // namespace kinova_gen3_ros2
