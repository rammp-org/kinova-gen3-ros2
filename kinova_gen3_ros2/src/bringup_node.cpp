// kinova_gen3_ros2/src/bringup_node.cpp
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "kinova_gen3_ros2/ros2_backend.h"
#include "kinova_gen3_ros2/robot_description.h"
#include "kinova_gen3_ros2/curobo_plan_client.h"
#include "kinova_gen3_ros2/goal_router.h"
#include "kinova_gen3_ros2/goto_ee_pose_server.h"
#include "kinova_gen3_ros2/goto_ee_poses_server.h"
#include "kinova_gen3_ros2/goto_joint_config_server.h"
#include "kinova_gen3_ros2/goto_joint_configs_server.h"
#include "kinova_gen3_ros2/goto_preset_server.h"
#include "kinova_gen3_ros2/arbitration_server.h"
#include "kinova_gen3_ros2/contact_params.h"
#include "kinova_gen3_ros2/contact_server.h"
#include "kinova_gen3_ros2/gripper_server.h"
#include "kinova_gen3_ros2/link_server.h"
#include "kinova_gen3_ros2/speed_scale_param.h"
#include "kinova_gen3_ros2/stabilization_server.h"
#include "kinova_gen3_ros2/stabilizer.h"
#include "kinova_gen3_ros2/message_mapping.h"
#include "kinova_gen3_ros2/stream_server.h"
#include "kinova_lowlevel/arm_link.h"
#include "kinova_lowlevel/contact_monitor.h"
#include "kinova_lowlevel/dynamics.h"
#include "kinova_lowlevel/feedback_tap.h"
#include "kinova_lowlevel/float_mode.h"
#include "kinova_lowlevel/gripper_controller.h"
#include "kinova_lowlevel/interface/arbiter.h"
#include "kinova_lowlevel/interface/supervisor.h"
#include "kinova_lowlevel/joint_impedance_mode.h"
#include "kinova_lowlevel/joint_position_mode.h"
#include "kinova_lowlevel/joint_torque_mode.h"
#include "kinova_lowlevel/joint_velocity_mode.h"
#include "kinova_lowlevel/rt_executor.h"
#include "kinova_lowlevel/sim_transport.h"
#include "kinova_lowlevel/telemetry.h"
#include "kinova_lowlevel/telemetry_consumers.h"
#include "kinova_lowlevel/transport.h"
#ifndef KINOVA_NO_KORTEX
#include "kinova_lowlevel/kortex_transport.h"
#endif
using namespace kinova;

namespace {
std::atomic<bool> g_stop{false};
void on_sigint(int) { g_stop.store(true); }

// How long to wait for arm_state_publisher's model. sheppy starts containers
// concurrently, so it may come up a little after us; the topic is latched, so
// order does not matter within this window.
constexpr std::chrono::seconds kDescriptionTimeout{30};
} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  std::string ip;
  // Dynamics resolves the EE frame BY NAME and throws if it is absent. The
  // model comes from /arm/robot_description, where every link carries the arm_
  // prefix. Always passed explicitly: core's own default names its test model.
  std::string ee_frame = "arm_end_effector_link";
  bool use_sim = false;
  int cpu = -1, prio = 80;
  double rate = 1000.0;
  double max_ref_speed = 0.0; // <=0 => seed from the URDF velocity limits
  // Per-cycle RT samples to a CSV. Empty => summary line only. The samples are
  // measured either way; before this they were drained and discarded, which
  // left the node unable to answer whether a stutter was ITS fault or the
  // plan's.
  std::string rt_csv;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto nxt = [&] { return std::string(argv[++i]); };
    if (a == "--sim")
      use_sim = true;
    else if (a == "--ip")
      ip = nxt();
    else if (a == "--cpu")
      cpu = std::stoi(nxt());
    else if (a == "--ee-frame")
      ee_frame = nxt();
    else if (a == "--rt-csv")
      rt_csv = nxt();
    else if (a == "--rt-priority")
      prio = std::stoi(nxt());
    else if (a == "--rate")
      rate = std::stod(nxt());
    else if (a == "--max-ref-speed")
      max_ref_speed = std::stod(nxt());
    else if (a == "--urdf") {
      // Rejected, not ignored: a stale flag must not look like the operator
      // chose the model.
      std::fprintf(stderr,
                   "--urdf was removed: the model comes from "
                   "/arm/robot_description (published by arm_state_publisher / "
                   "description.launch.py mount_file:=<mount.yaml>)\n");
      rclcpp::shutdown();
      return 2;
    }
  }

  // Fetch the model from arm_state_publisher BEFORE anything real-time exists:
  // the RT loop must never wait on DDS. It is rendered from the robot's mount
  // file, so gravity compensation, FK and the Jacobian are all in arm_mount.
  auto node = std::make_shared<rclcpp::Node>("kinova_gen3_node");
  const auto urdf_xml =
      kinova_gen3_ros2::wait_for_robot_description(node, kDescriptionTimeout);
  if (!urdf_xml) {
    if (rclcpp::ok()) // a SIGTERM during the wait is a clean stop, not this
      RCLCPP_FATAL(node->get_logger(),
                   "no model on %s after %lld s. It is published by "
                   "arm_state_publisher: ros2 launch kinova_gen3_description "
                   "description.launch.py mount_file:=<robot>/mount.yaml",
                   kinova_gen3_ros2::kRobotDescriptionTopic,
                   static_cast<long long>(kDescriptionTimeout.count()));
    // SIGTERM (docker stop) during the wait is a requested stop: exit 0. Read
    // before shutdown(), which would make ok() false either way.
    const bool interrupted = !rclcpp::ok();
    rclcpp::shutdown();
    return interrupted ? 0 : 1;
  }
  // Handle both SIGINT (Ctrl-C) and SIGTERM (e.g. `kill`/`kill %job`, which
  // defaults to SIGTERM, not SIGINT) -- rclcpp's own default handler logs and
  // begins context shutdown on either signal, but only setting g_stop actually
  // unblocks the RT loop (link.run) blocking the main thread. Installed here,
  // right after the wait (which relies on rclcpp's handler), and not after the
  // servers below: a signal under rclcpp's handler in between would shut the
  // context down under the entities still being created, and they throw.
  std::signal(SIGINT, on_sigint);
  std::signal(SIGTERM, on_sigint);
  // Core reduces the 13-DOF model to the seven joints on the chain to
  // ee_frame, locking the gripper at q = 0, which lumps its mass into the
  // wrist.
  // Built inside the try: Dynamics throws on a model it cannot use (ee_frame
  // absent, e.g. an unprefixed model on the topic), and that must reach the
  // FATAL below rather than std::terminate. Emplaced once and never reset, so
  // every reference taken below stays valid for the process lifetime.
  // sim_dyn: --sim only, the simulator's own gravity model (Dynamics is not
  // thread-safe, and the sim exchanges on the RT thread alongside `dyn`).
  std::optional<Dynamics> dyn, pump_dyn, sim_dyn;
  std::vector<std::string> js_names;
  Eigen::Matrix3d R_mount_base; // the base IMU's frame in arm_mount
  try {
    const auto q = kinova_gen3_ros2::base_in_mount(*urdf_xml);
    R_mount_base =
        Eigen::Quaterniond(q[0], q[1], q[2], q[3]).toRotationMatrix();
    dyn.emplace(UrdfXml{*urdf_xml}, ee_frame);
    pump_dyn.emplace(UrdfXml{*urdf_xml}, ee_frame);
    if (use_sim)
      sim_dyn.emplace(UrdfXml{*urdf_xml}, ee_frame);
    js_names =
        kinova_gen3_ros2::joint_state_names(*urdf_xml, dyn->joint_names());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(node->get_logger(), "model on %s: %s",
                 kinova_gen3_ros2::kRobotDescriptionTopic, e.what());
    rclcpp::shutdown();
    return 1;
  }
  // The driver's own record of the model it compensates with. The embodiment
  // line is in arm_state_publisher's log; this one is in ours, and the tilt is
  // read from the model, so a wrong robot shows here before torque is on.
  {
    std::string names;
    for (const auto &n : dyn->joint_names())
      names += (names.empty() ? "" : ",") + n;
    RCLCPP_INFO(
        node->get_logger(),
        "model from %s: mount tilt %.1f deg from vertical, ee_frame %s, "
        "joints [%s]",
        kinova_gen3_ros2::kRobotDescriptionTopic, dyn->mount_tilt_deg(),
        ee_frame.c_str(), names.c_str());
  }
  // The model is read once. A different one appearing later
  // (arm_state_publisher restarted with another mount, a second publisher)
  // would move TF -- and a restarted cuRobo -- away from the gravity this
  // driver keeps using, so say so, every time, until the driver is restarted.
  auto description_watch = kinova_gen3_ros2::watch_robot_description(
      node, *urdf_xml, [logger = node->get_logger()] {
        RCLCPP_ERROR(logger,
                     "a DIFFERENT model was published on %s; this driver is "
                     "still using the one it started with (TF may now disagree "
                     "with its gravity). Restart the driver.",
                     kinova_gen3_ros2::kRobotDescriptionTopic);
      });
  std::unique_ptr<Transport> base;
  if (use_sim) {
    JointFeedback init;
    auto sim = std::make_unique<SimTransport>(init);
    // Without a model the sim reports tau = 0 in position mode, where the real
    // arm reports ~g(q); the contact observer reads that as a full-gravity push
    // and trips ~200 ms after start.
    sim->set_gravity_model([&g = *sim_dyn](const JointVec &q, JointVec &tau) {
      g.gravity(q, tau);
    });
    base = std::move(sim);
  } else {
#ifndef KINOVA_NO_KORTEX
    if (ip.empty()) {
      RCLCPP_ERROR(rclcpp::get_logger("kinova_gen3_node"),
                   "real mode needs --ip");
      return 2;
    }
    // Every 1 kHz exchange() waits on the KORTEX SDK's UDP receive thread, so
    // it is created one priority below the RT loop, on the RT core. Without
    // it, it was pre-empted ~10k times in 30 min on flatbot (2026-10-22),
    // delaying replies up to 15 ms.
    base = std::make_unique<KortexTransport>(ip, "admin", "admin",
                                             prio > 1 ? prio - 1 : prio, cpu);
#else
    RCLCPP_ERROR(rclcpp::get_logger("kinova_gen3_node"),
                 "built without KORTEX; use --sim");
    return 2;
#endif
  }
  Seqlock<JointFeedback> snap;
  // Decorates Transport to stamp the gripper field into every outgoing frame.
  // NOT a ControlMode: modes are mutually exclusive, so making the gripper one
  // would mean giving up arm control to move it. Order follows core's own idiom
  // in apps/teleop_socket_server.cpp -- GripperController first, then
  // FeedbackTap.
  GripperController grip(*base);
  FeedbackTap tap(grip, snap);

  // Seed the reference rate limit from the URDF instead of taking
  // JointPositionParams' 0.5 rad/s default. That default is a conservative
  // bring-up value (trajectory_run overrides it from a CLI flag); left in place
  // here it throttles every joint to ~0.4x of what the arm can do, so any
  // planned trajectory faster than that is tracked late and per-joint by a
  // DIFFERENT amount — joints stop arriving together. Worse, the divergence
  // guard compares measured q against the PLANNED sample while the mode
  // commands the rate-limited reference, so the throttle manufactures the very
  // divergence that aborts the goal with PATH_TOLERANCE_VIOLATED.
  // --max-ref-speed <rad/s> still forces a slower cap for cautious on-robot
  // runs.
  JointPositionParams pos_params;
  if (max_ref_speed > 0.0)
    pos_params.max_ref_speed.setConstant(max_ref_speed);
  else
    dyn->velocity_limits(pos_params.max_ref_speed);
  JointPositionMode pos(*dyn, pos_params);
  JointImpedanceMode imp(*dyn);
  // The Supervisor holds all three modes because the streaming tier can open a
  // session in any of them. This node drives only trajectories (position and
  // impedance), so tau is never entered here -- but the supervisor needs it to
  // construct, and it defaults to gravity compensation with no tau_ff set.
  JointTorqueMode tau(*dyn);
  // The Supervisor holds every mode a streaming session can open in. Velocity
  // mode is STIFF by contract -- it tracks the commanded rate and does not
  // yield to contact -- and its max_qd is seeded from the URDF when left
  // non-finite, so the default here is already the hardware's rating rather
  // than a guess.
  JointVelocityMode vel(*dyn);

  // Unexpected-contact detection. The monitor and the float mode it switches
  // to run on the RT thread, so they share `dyn` with the modes. Read-only
  // parameters: thresholds are startup config, live tuning is PROFILE_CUSTOM
  // on the token-gated /set_contact_thresholds. With "off" no monitor is built
  // or attached.
  kinova_gen3_ros2::ContactNodeConfig contact_cfg;
  std::optional<ContactMonitor> contact;
  std::optional<FloatMode> floating;
  try {
    contact_cfg = kinova_gen3_ros2::declare_contact_params(*node);
    if (contact_cfg.detection != "off") {
      contact.emplace(*dyn, contact_cfg.monitor);
      floating.emplace(*dyn, contact_cfg.floating);
    }
  } catch (const std::exception &e) {
    RCLCPP_FATAL(node->get_logger(), "contact detection config: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  {
    const auto vec = [](const JointVec &v) {
      char b[128];
      std::snprintf(b, sizeof b, "[%g, %g, %g, %g, %g, %g, %g]", v[0], v[1],
                    v[2], v[3], v[4], v[5], v[6]);
      return std::string(b);
    };
    RCLCPP_INFO(node->get_logger(),
                "contact detection: %s, default θ = %s N·m, ceiling %s N·m",
                contact_cfg.detection.c_str(),
                vec(contact_cfg.profiles.normal).c_str(),
                vec(contact_cfg.profiles.ceiling).c_str());
    if (contact_cfg.detection == "off")
      RCLCPP_WARN(node->get_logger(),
                  "contact detection is OFF (contact_detection=off): the arm "
                  "will NOT stop on unexpected contact");
    else if (contact_cfg.detection == "observe")
      RCLCPP_WARN(node->get_logger(),
                  "contact detection is in OBSERVE mode: would-be trips are "
                  "reported on /diagnostics (Contact detection), the arm is "
                  "NOT stopped");
  }

  SampleRing ring(1u << 16);
  ExecutorConfig exec_cfg{rate, Pacing::kSleepSpin, {prio, cpu, true}};
  // A fault confirmed in feedback ends the RT run so ArmLink can hand the arm
  // back to its base and wait for /clear_faults (ArmLink requires it).
  exec_cfg.exit_on_fault = true;
  RtExecutor exec(tap, ring, exec_cfg);
  if (contact)
    exec.attach_contact(*contact, *floating);

  auto backend =
      std::make_shared<kinova_gen3_ros2::Ros2Backend>(node, js_names);

  // READ-ONLY on purpose: core's ArbitrationMode is a constructor argument with
  // no setter, so a dynamic parameter would appear to work and silently do
  // nothing. Defaults to "disabled" so every existing client and script keeps
  // working; that costs no safety, because estop() latches over BOTH modes.
  rcl_interfaces::msg::ParameterDescriptor mode_desc;
  mode_desc.read_only = true;
  mode_desc.description =
      "enforced | disabled. Launch-time only; core has no setter.";
  const std::string mode_str =
      node->declare_parameter("arbitration_mode", "disabled", mode_desc);
  if (mode_str != "enforced" && mode_str != "disabled") {
    RCLCPP_FATAL(node->get_logger(),
                 "arbitration_mode must be 'enforced' or 'disabled', got '%s'",
                 mode_str.c_str());
    return 1;
  }
  const auto arb_mode = (mode_str == "enforced")
                            ? interface::ArbitrationMode::kEnforced
                            : interface::ArbitrationMode::kDisabled;
  // "Expected" cannot be inferred from the node's own model: core reduces it to
  // the seven arm joints, so it never has a gripper DOF regardless of the
  // hardware. A robot genuinely built without one sets this false -- but its
  // model must still declare arm_robotiq_85_left_knuckle_joint, which
  // joint_state_names() requires: a gripper:=none render cannot start the node
  // today (gripper is not a launch argument, so no deployment renders one).
  const bool expect_gripper = node->declare_parameter("expect_gripper", true);

  // Router demuxes the Supervisor's single ActionServerPort by GoalId; the
  // pre-existing ExecuteJointTrajectory backend is the default (fall-through)
  // port.
  kinova_gen3_ros2::GoalRouter router(*backend);
  // Async cuRobo planning + the high-level server run on a reentrant group so
  // the plan round-trip never starves the ExecuteJointTrajectory
  // server/feedback.
  auto cb_group =
      node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  kinova_gen3_ros2::CuroboPlanClient planner(node, cb_group);
  // All the high-level servers share the router, planner and group, and must
  // be declared before `sup` so they outlive it (the router hands it their
  // ports). Each refuses a plan whose joint_names are not the model's arm
  // joints in chain order, the names /joint_states carries.
  const std::vector<std::string> arm_joints = dyn->joint_names();
  kinova_gen3_ros2::GoToEEPoseServer goto_server(node, router, planner,
                                                 cb_group, arm_joints);
  kinova_gen3_ros2::GoToJointConfigServer jc_server(node, router, planner,
                                                    cb_group, arm_joints);
  kinova_gen3_ros2::GoToPresetServer preset_server(
      node, router, planner, cb_group,
      kinova_gen3_ros2::load_preset_registry(*node), arm_joints);
  kinova_gen3_ros2::GoToEEPosesServer poses_server(node, router, planner,
                                                   cb_group, arm_joints);
  kinova_gen3_ros2::GoToJointConfigsServer jcs_server(node, router, planner,
                                                      cb_group, arm_joints);

  // Core takes a SupervisorDeps aggregate rather than positional arguments, so
  // the mode/port wiring reads by name.
  interface::SupervisorDeps deps;
  deps.pos = &pos;
  deps.imp = &imp;
  deps.tau = &tau;
  deps.vel = &vel;
  deps.exec = &exec;
  deps.snap = &snap;
  deps.pump_dyn = &*pump_dyn;
  deps.stream =
      backend.get();     // Ros2Backend publishes /joint_states + /ee_state
  deps.action = &router; // GoalRouter demuxes the single ActionServerPort
  deps.grip = &grip;     // was nullptr: every setpoint was silently dropped
  // Null with contact_detection=off. The Supervisor refuses to construct
  // unless the profiles validate and share the monitor's ceiling.
  deps.contact = contact ? &*contact : nullptr;
  deps.contact_profiles = contact_cfg.profiles;
  interface::Supervisor sup(deps);
  // Supervisor implements CommandSink, StreamSink AND GripperSink, so it is
  // passed three times -- the idiom core's own tests use (Arbiter arb{sink,
  // sink, sink, mode, seed}).
  interface::Arbiter arb(sup, sup, sup, arb_mode);
  // global_speed_scale (driver #114): declared after sup so it is destroyed
  // first. Wired to the Supervisor directly: the scale is never token-gated.
  // Its startup value (the deployment default) is applied here, before
  // sup.start(), so the sampler starts at it. A refused or out-of-range value
  // is fatal.
  std::unique_ptr<kinova_gen3_ros2::SpeedScaleParam> speed_scale;
  try {
    speed_scale =
        std::make_unique<kinova_gen3_ros2::SpeedScaleParam>(node, sup);
  } catch (const std::exception &e) {
    RCLCPP_FATAL(node->get_logger(), "global_speed_scale: %s", e.what());
    return 1;
  }
  // Declared AFTER arb so it is destroyed FIRST: it must stop accepting ROS
  // calls before arb stops delegating, and arb before sup goes away. (The
  // servers are declared before sup and so outlive all of it, as the comment
  // above requires.)
  kinova_gen3_ros2::ArbitrationServer arbitration_server(
      node, arb, use_sim ? std::string("sim") : ip);
  // Wired to the Arbiter, not the Supervisor: that is how setpoint tokens get
  // checked at all. Declared here so it is destroyed before arb stops
  // delegating.
  kinova_gen3_ros2::StreamServer stream_server(node, arb);
  // Wired to the Arbiter, exactly like StreamServer: that is what makes the
  // gripper's token load-bearing. There is no session to open --
  // Arbiter::on_gripper_setpoint gates on admit(token) alone.
  // arb again as the contact source: new gripper setpoints are refused (with a
  // WARN) while a contact stop is latched.
  kinova_gen3_ros2::GripperServer gripper_server(node, arb, expect_gripper,
                                                 &arb);
  // Wired to the Arbiter: the threshold set is gated on the token.
  kinova_gen3_ros2::ContactServer contact_server(
      node, arb, contact_cfg.detection, contact_cfg.debug_topic,
      {js_names.begin(), js_names.begin() + kinova::kNumJoints});
  backend->set_gripper_sink(&arb);
  // 20 Hz is enough for a gripper and keeps the pump thread free of a second
  // publisher; Ros2Backend::publish_state stamps /joint_states from node->now()
  // the same way.
  auto gripper_timer = node->create_wall_timer(
      std::chrono::milliseconds(50),
      [&gripper_server, node]() { gripper_server.publish_state(node->now()); });

  // Every command path now goes through the Arbiter rather than straight to the
  // Supervisor. Nothing else about the servers changes.
  backend->set_command_sink(&arb);
  goto_server.set_command_sink(&arb);
  jc_server.set_command_sink(&arb);
  preset_server.set_command_sink(&arb);
  poses_server.set_command_sink(&arb);
  jcs_server.set_command_sink(&arb);

  // The link to the arm: connects (retrying forever while the arm is off or
  // the link is down), runs the RT loop, and on a fault hands the arm back to
  // its base and waits for /clear_faults. The Supervisor listens, so goals halt
  // and work is refused while the arm is unavailable.
  ArmLink link(tap, exec, &sup);
  // /clear_faults also clears a contact stop, first.
  std::function<bool()> clear_contact;
  if (contact)
    clear_contact = [&sup] { return sup.clear_contact(); };
  kinova_gen3_ros2::LinkServer link_server(node, link,
                                           use_sim ? std::string("sim") : ip,
                                           g_stop, std::move(clear_contact));

  // /arm/base_imu at ~200 Hz from the feedback snapshot, on its own group so it
  // never queues behind a service.
  auto imu_pub = node->create_publisher<sensor_msgs::msg::Imu>(
      kinova_gen3_ros2::kBaseImuTopic, rclcpp::SensorDataQoS());
  auto imu_group =
      node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto imu_timer = node->create_wall_timer(
      std::chrono::milliseconds(5),
      [&snap, imu_pub, node] {
        JointFeedback fb;
        if (snap.load(fb) && fb.base_imu.valid)
          imu_pub->publish(
              kinova_gen3_ros2::to_imu_msg(fb.base_imu, node->now()));
      },
      imu_group);

  // Held-object stabilization: takes the arm itself while something is held
  // and nobody has control (design 2026-11-28). Declared after everything it
  // calls, so it is destroyed first; its thread is stopped before sup.stop().
  kinova_gen3_ros2::Stabilizer stabilizer(
      {arb, arb, sup,
       [&arbitration_server](const std::string &id) {
         return arbitration_server.acquire_if_free(id);
       },
       [&arbitration_server](const interface::Token &t) {
         return arbitration_server.release_if_owner(t);
       },
       [&arbitration_server](const interface::Token &t,
                             const std::function<void()> &f) {
         return arbitration_server.as_owner(t, f);
       },
       [&sup] { return sup.arm_ready(); },
       [&snap](JointFeedback &fb) { return snap.load(fb); },
       [logger = node->get_logger()](const std::string &m) {
         RCLCPP_INFO(logger, "%s", m.c_str());
       }},
      R_mount_base);
  kinova_gen3_ros2::StabilizationServer stabilization_server(node, stabilizer);
  arbitration_server.set_control_ended_listener(
      [&stabilization_server](kinova_gen3_ros2::ControlEnded e) {
        stabilization_server.notify_control_ended(e);
      });

  // A signal during setup is a requested stop: do not connect to the arm.
  if (g_stop.load()) {
    rclcpp::shutdown();
    return 0;
  }
  sup.start();
  stabilization_server.start();

  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  std::thread ros_spin([&] { ex.spin(); });
  // Drain thread. It used to pop samples and discard them, so the node measured
  // its own 1 kHz timing and then threw the measurement away -- the one thing
  // you need when someone reports a stutter. All formatting and file I/O
  // happens HERE, off the RT thread, which is the whole point of the ring.
  std::thread drain([&] {
    TelemetrySink sink(rt_csv);
    CycleSample s;
    auto last = std::chrono::steady_clock::now();
    while (!g_stop.load()) {
      while (ring.pop(s))
        sink.consume(s);
      const auto now = std::chrono::steady_clock::now();
      if (now - last >= std::chrono::seconds(5)) {
        // Percentiles are cumulative since startup, not per interval; the CSV
        // is the one to read for a rolling view of a specific run.
        RCLCPP_INFO(node->get_logger(), "rt: %s dropped=%llu",
                    sink.console_line().c_str(),
                    static_cast<unsigned long long>(ring.dropped()));
        last = now;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    while (ring.pop(s))
      sink.consume(s);
    RCLCPP_INFO(node->get_logger(), "rt final: %s dropped=%llu",
                sink.console_line().c_str(),
                static_cast<unsigned long long>(ring.dropped()));
  });

  RCLCPP_INFO(
      node->get_logger(),
      "kinova_gen3_node up (%s); arbitration=%s; actions: "
      "/execute_joint_trajectory, "
      "/go_to_ee_pose, /go_to_joint_config, /go_to_preset, /go_to_ee_poses, "
      "/go_to_joint_configs; control: "
      "/acquire_control, /release_control, /revoke_control, /estop, "
      "/control_status; "
      "streaming: /open_stream, /close_stream, /list_controllers, /setpoint/*, "
      "/stream_status; gripper: /setpoint/gripper, /gripper_state; "
      "link: /clear_faults; contact: /set_contact_thresholds; "
      "stabilization: /arm/base_imu, stabilize_when_holding",
      use_sim ? "sim" : "real", mode_str.c_str());
  RCLCPP_INFO(node->get_logger(),
              "max_ref_speed [rad/s] = %.2f %.2f %.2f %.2f %.2f %.2f %.2f (%s)",
              pos_params.max_ref_speed[0], pos_params.max_ref_speed[1],
              pos_params.max_ref_speed[2], pos_params.max_ref_speed[3],
              pos_params.max_ref_speed[4], pos_params.max_ref_speed[5],
              pos_params.max_ref_speed[6],
              max_ref_speed > 0.0 ? "--max-ref-speed" : "URDF limits");
  // The RT loop runs on the main thread inside the link; returns when g_stop
  // is set. Arm-side events (fault, disconnect, arm off) never get out of it:
  // only a configuration error does.
  int rc = 0;
  try {
    link.run(g_stop);
  } catch (const std::logic_error &e) {
    RCLCPP_FATAL(node->get_logger(), "this driver cannot drive this arm: %s",
                 e.what());
    rc = 1;
    g_stop.store(true); // the drain thread runs until g_stop
  }

  stabilization_server.stop();
  sup.stop();
  base->safe_shutdown();
  ex.cancel();
  ros_spin.join();
  drain.join();
  rclcpp::shutdown();
  return rc;
}
