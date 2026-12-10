# Changelog

## Unreleased

## 2.3.2 — 2026-12-10

This release moves the RAMMP-CuRobo pin to v2.2.0, so the image builds the same
`rammp_curobo_interfaces` the planner serves. No behaviour change: this node does not
send the new `seed_traj` field, and every goal plans as before.

- `kinova_gen3.repos` pins RAMMP-CuRobo `v2.2.0` (was `v2.1.0`), so this image builds
  the same `rammp_curobo_interfaces` the planner serves. Its `PlanToPose` and
  `PlanToJoints` append `seed_traj` (RAMMP-CuRobo#89), which this node does not send:
  every goal plans as before.
  *Do:* nothing.

## 2.3.1 — 2026-12-09

This release moves the driver pin to kinova-gen3-driver v2.2.0. The driver now runs its
trajectory sampler thread at `SCHED_FIFO` 5, which removes the rough arm motion on a
loaded host (rammp-deployments#280). On snorlax with six cameras running, stalls over
5 ms went from 4.0 per second of motion to none. No ROS interface changes.

- The arm log prints `Supervisor: sampler thread SCHED_FIFO 5` at start. With no
  `rtprio` grant it prints why the thread stays normal, and the node runs as before.

## 2.3.0 — 2026-12-08

This release adds arm fault recovery, holds an arm already at its GoTo target, and
restores the default contact thresholds on `/reset`. It uses the recovery API from
kinova-gen3-driver v2.1.0 (#125), RAMMP-CuRobo v2.1.0 and `rammp-base:2.4.0-jp6`.

- `/recover_joint_limits` (`std_srvs/Trigger`, no token) and a `Joint limits`
  diagnostics task, for driver joint-limit recovery (rammp-deployments#147). The
  driver refuses goals and stream opens while a joint is past its limit; the node logs
  the reason on a goal refusal, a GoTo goal that was planning settles INVALID_GOAL
  with it, and a stream open carries it. The startup jog (first connect, at most
  0.15 rad) needs no call. Needs the driver with joint-limit recovery. While the
  driver has not checked the limits on the current run's feedback (the link is down,
  or just back), the task is STALE with `state` `unchecked` and the service does not
  report `within limits`.
- New package `kinova_gen3_recovery`: the `arm_recovery` system engine for the
  rammp-orchestrator. It reads `/diagnostics`, shows a "Recover arm" button through
  the UI bridge, and guides the operator through clearing faults and recovering joints outside
  their limits. Once healthy, the panel offers Open gripper, Close gripper, GO HOME,
  GO HOME LEVEL and Done. Done finishes after the world-state write succeeds.
- `go_to_preset`, `go_to_joint_config` and `go_to_ee_pose` no longer move the arm when it
  is already at the target (#98). cuRobo answered such a goal with a trajectory out and
  back; now the planner is skipped and the arm holds where it is when it is at rest and
  every joint is within 0.01 rad of a joint-space target, or the tool (`arm_tool_frame`)
  is within 2 mm and 0.01 rad of a pose target. The goal still goes through the supervisor and returns
  `SUCCESSFUL` with no planning phase. Canceling a GoTo goal that is not
  planning (a hold, or a plan already back from the planner) no longer cancels the plan
  another GoTo goal is waiting on. A `go_to_ee_pose` goal whose pose is already met is not moved to
  its `preferred_joints`. *Do:* nothing.
- The node subscribes to `/reset` (`std_msgs/Empty`) and puts the contact thresholds back
  on the `default` profile when a message arrives (#100), so thresholds a client set
  with `/set_contact_thresholds` and never restored do not outlive its action. The
  orchestrator publishes `/reset` once it has started and after every engine execution.
  The reset is not token-gated: any node may publish it, and it applies under
  `arbitration_mode:=enforced` (#101 revisits that). Not subscribed with
  `contact_detection:=off`.
  *Do:* add `/reset` to the arm node's `subscribes` in a deployment manifest. A client
  that needs its thresholds across a `/reset` has to set them again afterwards.

## 2.2.0 — 2026-12-05

A minor release. `GoToPreset` serves `orientation_hold` (`HOLD_LEVEL`), so a held
container goes to a preset without tipping, and `/go_to_ee_pose` takes
`preferred_joints`, the arm configuration a pose goal should end near. Both are fields
appended to their goals with defaults meaning today's behaviour. The new
`kinova_gen3_panel` package adds a web page for testing the arm. The image builds on
`rammp-base:2.4.0-jp6` (rammp-interfaces-ros2 2.3.0) and pins RAMMP-CuRobo v2.1.0, which
plans both new fields; deploy them together.

- `/go_to_ee_pose` takes `preferred_joints` (#92): the arm configuration a pose goal
  should end near, forwarded to RAMMP-CuRobo's `PlanToPose.preferred_joints`. Empty
  means today's behaviour; a length other than 0 or 7, or a non-finite value, is
  refused. Needs rammp-interfaces-ros2 v2.3.0 (via `rammp-base:2.4.0-jp6`) and
  RAMMP-CuRobo v2.1.0, the pins below.
  *Do:* nothing; a goal without the field behaves as before.
- `GoToPreset` serves `orientation_hold` (`HOLD_LEVEL`): the arm carries a held object to the
  preset keeping its tilt, forwarded to RAMMP-CuRobo's `PlanToJoints.hold`. Needs
  rammp-interfaces-ros2 v2.3.0 (via `rammp-base:2.4.0-jp6`) and RAMMP-CuRobo v2.1.0, the
  pins below. *Do:* nothing; a goal without the field behaves as before.
- New package `kinova_gen3_panel`: a web page and rclpy node (`arm_panel`) for testing the
  arm through the arm node, with jogging, planned moves, an e-stop and live data. It has
  no authentication and binds all interfaces by default; see `docs/panel.md`.
- The image builds `FROM rammp-base:2.4.0-jp6` (was `2.2.0-jp6`), which carries
  rammp-interfaces-ros2 2.3.0. 2.2.0 added `AddObstacles` and `CollisionBox`, which
  this node does not use; 2.3.0 appends `GoToEEPose.preferred_joints` and
  `GoToPreset.orientation_hold`, which this node serves (#93, #94). The
  base's Cyclone config is unchanged.
- `kinova_gen3.repos` pins RAMMP-CuRobo `v2.1.0` (was `v2.0.0`). Its
  `rammp_curobo_interfaces` appends `PlanToPose.preferred_joints` and
  `PlanToJoints.hold`, which this node sends (#93, #94).

## 2.1.0 — 2026-11-16

A minor release. The model can carry Kinova's sensor puck between the flange and the
gripper (opt-in per robot), and the image builds on `rammp-base:2.2.0-jp6`, which
carries rammp-interfaces-ros2 2.1.0 (additive only). Same driver and RAMMP-CuRobo
pins as 2.0.0.

A robot whose `mount.yaml` sets `wrist: sensor_puck` (flatbot and gen_1_5 in
rammp-deployments since its #149) needs this release: 2.0.0's renderer rejects the
key and `arm_state_publisher` fails at launch. Its planner data must use the same
14 mm (rammp-deployments#149).

- `mount.yaml` takes an optional `wrist: sensor_puck`, for Kinova's sensor puck
  (KR44492) between the flange and the gripper. The model gains `arm_sensor_puck_link`,
  and the gripper and `arm_tool_frame` move 14 mm further out (`arm_tool_frame` at
  0.134 m). A mount without the key renders exactly as before.
  *Do:* add the key to the `mount.yaml` of every robot with a puck, and re-check
  anything tuned against `arm_tool_frame` there: it is now 14 mm further out.
- The image builds `FROM rammp-base:2.2.0-jp6` (was `2.0.0-jp6`), which carries
  rammp-interfaces-ros2 2.1.0. That release only adds: `ExecuteAction`'s goal appends
  `token`, plus three new orchestrator and UI-bridge types, none of which this node
  uses. Clients on 2.0.0 interfaces are unaffected. The base's Cyclone config no longer lists
  `<NetworkInterface autodetermine="true"/>`, which was already Cyclone's default, so
  a deployment can pin the arm's NIC by appending a one-element file to
  `CYCLONEDDS_URI` (rammp-org/rammp-deployments#136). With `ROS_LOCALHOST_ONLY=1` the
  node now binds `lo` only, not `lo` plus a real NIC.
  *Do:* nothing, unless a robot relied on `ROS_LOCALHOST_ONLY=1` also reaching the
  network.

## 2.0.0 — 2026-11-04

A major release. The arm is described in its own mounted frame (`arm_mount`, every
name prefixed `arm_`), so tilted mounts plan and move correctly. The node survives arm
faults and disconnects instead of exiting, stops on unexpected contact, runs compliant
(impedance) motion on every command path, and plans through several targets in one
motion. `/estop` speaks the new `EStop` message and tracks each source's stop.

Built against **kinova-gen3-driver 2.0.0**, **RAMMP-CuRobo 2.0.0** and
**rammp-interfaces-ros2 2.0.0** (via `rammp-base:2.0.0-jp6`), pinned in
`kinova_gen3.repos` and the `Dockerfile` (#78). Move all four together,
on every robot, dojo included. With RAMMP-CuRobo 1.1.0 or earlier, every GoTo goal
settles `PLANNING_FAILED`. Clients must rebuild against rammp-interfaces-ros2 2.0.0.

### Upgrading from 1.1.0

**Names and frames.**

- Every arm joint and link name now starts with `arm_`, and the model's root is
  `arm_mount` (Z against gravity when the chair is level). `/joint_states` carries
  `arm_joint_1`…`arm_joint_7` and `arm_robotiq_85_left_knuckle_joint`, taken from the
  model. There is a new frame `arm_tool_frame`, cuRobo's `tool_frame`, 0.120 m beyond
  the flange (#47).
  *Do:* rename `joint_N` → `arm_joint_N` and `base_link` → `arm_mount` in clients,
  configs and saved data.
- `GoToEEPose` requires `frame_id: arm_mount`. `base_link` is rejected, and the node
  log gives the reason. On flatbot and gen_1_5, Cartesian numbers change by the 30°
  mount (intended) (#47).
  *Do:* re-record saved poses on tilted robots.
- Trajectory `joint_names` are checked, not ignored (#68, closes #11). An
  `execute_joint_trajectory` goal whose `joint_names` are not exactly
  `arm_joint_1`…`arm_joint_7`, in order, is rejected, and so is one with no names. A
  non-empty `path_tolerance` or `goal_tolerance` must name the same joints in the same
  order. A planned move whose cuRobo trajectory names other joints, or orders them
  differently, settles `PLANNING_FAILED` and never executes.
  *Do:* update clients that still send `joint_1`…`joint_7`: arm-examples,
  RAMMP-generalized's `make_ros_goal`, microwave-playground.
- On a tilted mount (more than 0.5° from level), `GoToEEPose` refuses a plan whose
  `header.frame_id` is not `arm_mount`, rather than moving the arm off by the tilt
  (#47). RAMMP-CuRobo 2.0.0 plans in `arm_mount` and stamps the frame.

**Launch and model.**

- The arm's model is rendered at launch from the robot's `mount.yaml` and published,
  latched, on `/arm/robot_description` by `arm_state_publisher` (#47).
  `description.launch.py` and `bringup.launch.py` require `mount_file`, with no
  default. The build no longer produces `kinova_gen3.urdf` or `kinova_gen3_7dof.urdf`,
  and `expand_model.py` is gone. `kinova_gen3_render.py --mount --out` renders a model
  for the bench.
  *Do:* give every robot a `mount.yaml` and run `arm_state_publisher` alongside the
  driver (see `docs/getting-started.mdx`).
- `kinova_gen3_node --urdf` is removed. The node reads `/arm/robot_description` before
  the RT loop starts. It waits 30 s, then fails with an error naming
  `arm_state_publisher`. `--ee-frame` defaults to `arm_end_effector_link`. The node logs
  the model's mount tilt at startup. If a different model is published later, it logs
  an ERROR and keeps the startup model until restarted (#47).
  *Do:* drop `--urdf` from launch commands.
- The driver's model is the upstream Kinova composition, replacing the hand-edited
  `models/gen3_7dof_2f85.urdf` (#47):
  - The bracelet is the no-vision one (0.364 kg, was the 0.500 kg vision variant); the
    xacro's `camera` arg defaults to `false`.
  - The wrist is 0.572 kg lighter (no D415 or mount). *Do:* put a real wrist camera's
    mass in the model.
  - Joint limits on j2/j4/j6 tighten to Kinova's ±2.24/±2.57/±2.09 rad (were
    ±2.41/±2.66/±2.23). `test_model_parity.py` pins both.

**Behaviour.**

- `/joint_states` `effort` flips sign. It is now the torque the actuator applies, ≈
  `+g(q)` at a free hold, instead of KORTEX's raw reaction sign. The driver normalizes
  it at its transport boundary (kinova-gen3-driver 2.0.0).
  *Do:* check any consumer that compares effort to a gravity model.
- `/joint_states` and `/ee_state` publish at ~50 Hz, down from ~100 Hz. Each pump tick
  is decimated by the new `state_publish_divisor` (default 2). Both topics stay on the
  same ticks (#46).
- A `QUEUE` trajectory goal sent while another goal is running is refused: it settles
  `INVALID_GOAL`, and the running goal carries on. On an idle arm, `QUEUE` runs as
  before (`preemption = 0` still maps to it). The driver dropped queueing because it
  was unsafe as built.
  *Do:* plan one goal through all the waypoints, or use `go_to_ee_poses` /
  `go_to_joint_configs` (kinova-gen3-driver#84).
- `ExecuteJointTrajectory`'s `gains` is now an `ImpedanceGains` (retyped in
  rammp-interfaces-ros2 2.0.0) (#44).
- The node no longer exits on an arm fault or disconnect. It waits for `/clear_faults`
  (see Added). Supervisors that restarted the container on exit no longer see one.

**E-stop** (#76).

- `/estop` speaks the new `EStop` message (rammp-interfaces-ros2 2.0.0, its #30,
  mirroring `rammp::EStop` in rammp-rtps). `bool engaged` is now `uint8 state`
  (`STATE_NOT_ENGAGED = 0`, `STATE_ENGAGED = 1`; any nonzero `state` engages), and
  `pub_seq`, `clear_target` and `clear_pub_seq` are appended.
- **A plain `NOT_ENGAGED` is no longer a clear.** The node keeps each `source`'s newest
  state and stops while any source is engaged. A `NOT_ENGAGED` heartbeat from another
  source never releases, and a clear attempt (`clear_target` set) never changes its
  sender's own state, so on the chair the arm releases exactly when the MIB does.
  Without a MIB, release a stop by sending `NOT_ENGAGED` under the `source` that
  engaged it. There is no deadman in the node: a source that goes silent after
  `ENGAGED` keeps the arm stopped.
- `/estop` is subscribed best-effort, not reliable, so it matches the firmware e-stop
  nodes (the joystick and the MIB), which publish best-effort. It still matches
  reliable publishers such as `ros2 topic pub`.
- `estop_clear_max_age_s` is removed, with its launch argument. Staleness no longer
  decides a release and the stamp is never read; an old params file that still sets
  the key loads and ignores it.
  *Do:* move every other `/estop` publisher to the new fields and the heartbeat /
  clear-attempt rules: the web app's button, the capability engines' `fake_driver.py`,
  the release-check harness, and rammp-rtps's `EStopBroadcast`.

### Added

**Compliant (impedance) execution everywhere** (#44, kinova-gen3-driver#63).

- Every command path accepts an `ImpedanceGains`: a named profile (soft / medium /
  stiff), custom gains, or the session default. That covers trajectory and GoTo goals
  and stream opens.
- `/set_gains` (`rammp_arm_interfaces/srv/SetGains`, token-gated) sets the session
  default. It touches no live mode.
- GoTo goals run under impedance use a relaxed divergence guard: 0.60 rad, against
  0.35 rad for position.
- Two new stream controllers, `joint_velocity_impedance` and `ee_twist_impedance`, the
  compliant velocity and twist tiers.

**Fault survival** (#63, kinova-gen3-driver#96, #59, #100).

- The node runs the driver's `ArmLink`. An arm that is off or unreachable is retried
  every second, forever, including one still booting.
- A fault hands the arm back to its base and waits for `/clear_faults`
  (`std_srvs/Trigger`, new). Faults include e-stop, protective stop, the arm taken out
  of low-level, a rejected command, or the link lost while running.
- While the arm is unavailable, in-flight goals settle `HALTED`, and new goals and
  streams are refused.
- New `Arm link` task on `/diagnostics`. The `Arm` task goes STALE when feedback is
  over 1 s old.
- Only a robot with the wrong joint count still exits (FATAL, exit 1).

**Contact detection** (#67, kinova-gen3-driver#109, closes the code side of #24).

- An unexpected contact stops the arm and floats it. A goal running at the trip ends
  `-11 CONTACT_STOP`, distinct from `-9 HALTED`; so does a GoTo goal still planning.
- While latched, every motion action, stream open and gripper setpoint is refused with
  the reason. `/clear_faults` clears a contact stop as well as a fault, in one call.
- `contact_detection`: `enforce` (default), `observe` or `off`. Observer gain,
  debounce, threshold profiles, the threshold ceiling and float settings are read-only
  launch parameters. A bad value fails startup, naming the parameter and the joint.
- `/set_contact_thresholds` (token-gated) switches the profile, or sets exact per-joint
  values for live tuning. Nothing is clamped: an out-of-range request is refused.
  Default thresholds are `[16,16,12,12,4,4,4]` N·m, sensitive `[8,8,6,6,2,2,2]`, loose
  `[24,24,18,18,6,6,6]`, ceiling `[30,30,22,22,7,7,7]`.
- New `Contact detection` task on `/diagnostics`: mode, phase, profile, residuals, and
  the last trip.
- `/contact_monitor/residual` (only with `contact_debug_topic:=true`) publishes the
  per-joint residual at 50 Hz, for tuning.
- `--sim` installs the sim gravity model, so the sim does not false-trip.
- Runbook: `docs/on-robot-runbook.md`; contract: `docs/interface.md` "Contact stops".

**Motion.**

- A `global_speed_scale` parameter (#73, kinova-gen3-driver#114): one live setting,
  `[0.01, 1.0]`, that slows every arm motion: trajectories and planned moves, joint
  velocity and twist streams (stiff and compliant) and joint position streams. Pose
  streams: the joint-rate cap follows the scale; end-effector speed is not defined.
  Joint torque streams and the gripper are unaffected. Anyone may set it (no token).
  - The params-file value is the deployment default, applied at startup and again on
    every restart. An out-of-range startup value is fatal, and so is an integer:
    write `1.0`, not `1`.
  - `ros2 param set /kinova_gen3_node global_speed_scale 0.5` takes effect live,
    ramped (at most 2.0 per second). A refused set fails with the driver's reason.
  - New `Speed scale` task on `/diagnostics`.
- `go_to_ee_poses` and `go_to_joint_configs` move through a list of targets in one
  motion (#65, rammp-interfaces-ros2#21).
  - Each target (`EEPoseTarget` / `JointConfigTarget`) carries its own leg's
    `speed_scale`, `orientation_hold` (poses only) and `blend_radius`.
  - Each leg is planned from the last point of the one before. RAMMP-CuRobo's
    `/rammp_curobo/blend` joins the legs, and the result runs once.
  - A planning failure ends the goal `PLANNING_FAILED` before anything moves, as
    `leg k/N: <reason>` or `blend: <reason>`. A cancel stops the chain before the next
    leg.
  - Known limit: another GoTo goal sent mid-chain can collide with it in the planner
    (`planner busy`).
- `/ee_state` carries the external EE wrench (#46). While contact detection runs and
  its observer has settled, the wrench is the momentum observer's estimate, which
  stays accurate in motion and trails by about 25 ms. Otherwise it is the quasi-static
  `g(q) − τ` estimate: with detection off, for ~200 ms after each start or clear, and
  while the link waits for `/clear_faults` (#70, kinova-gen3-driver#112).
- `home` and `rest` are required preset names, and every node has both (#50,
  kinova-gen3-driver#86). They are registered even when `preset_names` omits them.
  `home` defaults to Kinova's factory Home, `rest` to Kinova's Retract with joint 4
  at -2.356 rad (#55). Installations override the angles in config. There is no `zero`
  preset.

**Arbitration.**

- `acquire_control` takes an optional pre-generated `token` (#58,
  kinova-gen3-driver#89), so an orchestrator can share one key across several
  resources. Left all-zero (the default), the driver mints one as before.

**Real-time.**

- Bringup creates the Kortex SDK's UDP receive thread at SCHED_FIFO `--rt-priority`−1
  on the RT core (`--cpu`). The TCP receive and keepalive threads stay normal (#62,
  kinova-gen3-driver#98, rammp-deployments#120). On flatbot under the full perception
  load, overruns over 30 min fell from 66–148 to 9, with no comm timeouts.

**Build and CI.**

- The required `smoke` CI leg builds the composition a PR proposes: the same-named
  companion branch in the driver and interfaces repos, else `dev`. It does this through
  `CORE_REF` and the new `INTERFACES_REF` Docker build arg. The released-pins build
  survives as the informational `smoke-released` (#45).
- The image contains `kinova_gen3_description`, so `arm_state_publisher` runs from it.
  The 1.1.0 image lacked it, although the deployment manifest already ran
  `description.launch.py` from it (#47).

### Fixed

- `/tf` is published on every `/joint_states`, not throttled to robot_state_publisher's
  default 20 Hz. `description.launch.py` sets `publish_frequency` to 1000 (#61, #74). Before,
  /tf came at 16.4 Hz with 61 ms gaps, so half of the wrist camera's frames waited for a
  future transform.
- `GoToPreset rest` can be planned to. The factory Retract self-collides in cuRobo's
  sphere model (the gripper overlaps the shoulder link by 27 mm), and every plan from
  home failed `IK_FAIL`. Joint 4 opens from -2.548 to -2.356 rad (#55).
- `Ros2Backend::settle` logs a refused terminal goal transition instead of letting the
  exception terminate the node with the arm powered (#64, closes #7).
- Test-only: the contact tests stop their executor safely, with no lost-cancel hang or
  teardown segfault (#71, closes #69).
- Docs: the GoToEEPose guide link in the planned-moves guide (#52). The README now
  covers queue refusal (#66), and the README and `docs/interface.md` the observer wrench (#70).

## 1.1.0 — 2026-10-02

> **RESOLVED 2026-10-02: the three dependency releases exist and the pins have
> moved.** Until then this branch did not build from its own declared sources —
> a clean `vcs import` + `docker build` failed to compile `message_mapping.cpp`
> and `curobo_plan_client.cpp`, and verification ran via a hand-mounted
> four-source colcon workspace on the Jetson. The record, with the pins as they
> were:
>
> | Dependency                                           | Was pinned                                                            | Now pinned                        | Release                                   |
> | ---------------------------------------------------- | --------------------------------------------------------------------- | --------------------------------- | ----------------------------------------- |
> | `kinova-gen3-driver` (`kinova_gen3.repos`)           | `v1.1.1` (no `TrajectoryGoal::speed_scale`, no `kMinSpeedScale`)      | `v1.2.0`                          | `speed_scale` + runtime override          |
> | `RAMMP-CuRobo` (`kinova_gen3.repos`)                 | `v1.0.0` (`PlanToPose.action` lacks `hold`/`approach_via`)            | `v1.1.0`                          | pose constraints + via point              |
> | `rammp-interfaces-ros2` (base image in `Dockerfile`) | v1.0.0 via `rammp-base:1.0.0-jp6` (an in-tree 1.1.0 was never tagged) | v1.1.0 via `rammp-base:1.1.0-jp6` | `speed_scale` + `orientation_hold` fields |

> **`approach_offset` has been REMOVED from the arm interface, not shipped.**
> It was plumbed end to end and provably reached cuRobo (an oversized offset
> made a plan infeasible, which an ignored field could not do), but what it did
> to a trajectory was never understood and on-arm runs produced motion the
> operator described as "very strange". Everything measured is in #40, including
> the two documented claims about it that turned out false. The planner keeps
> the capability; nothing drives it.

### Added

- `GoToEEPose` accepts `orientation_hold` (`HOLD_NONE`, `HOLD_LEVEL` or
  `HOLD_FIXED`, constants on the goal) and `speed_scale`. `GoToJointConfig`,
  `GoToPreset` and `ExecuteJointTrajectory` accept `speed_scale` only. Both
  fields default to off, so existing goals behave as before.
- An unknown hold mode is **refused**, in the server and again in
  `CuroboPlanClient`, rather than treated as `HOLD_NONE`. Running an
  unconstrained move for a caller who asked for a held one would look like
  success, which is the worst way for this to fail.
- A hold the planner cannot satisfy — a goal orientation that disagrees with
  where the arm is — settles `PLANNING_FAILED (-7)` with the measured deviation
  in `error_string`, refused before planning rather than silently re-aimed.
- Superseded before release, never published: an earlier cut carried
  `ToolAxisLock` (six per-axis booleans plus a reference frame) and
  `ApproachOffset`. Per-axis holds expressed a mechanism rather than a request;
  position holds could only ever mean "travel along one base axis", and the
  general case is not expressible through the planner's diagonal constraint
  weighting at all; and the frame field could be set and silently disregarded.
- `speed_scale` is passed to the driver's `TrajectoryGoal`, which runs the
  trajectory slower by dilating its executor clock. An out-of-range value is
  refused with a reason in the node log, not clamped.
- Interface change: fields appended at the end of existing messages with
  defaults, plus two new messages. A **minor** bump of `rammp-interfaces-ros2`
  (released as 1.1.0 — the earlier in-tree 1.1.0 was never tagged), under
  Cyclone DDS.

### Known limitations

- A refused goal returns a bare action rejection with no payload; the reason is
  logged server-side only (`kinova-gen3-ros2#39`).

### Fixed

- `kinova_gen3.repos` stated the interface versioning rule backwards; it now
  points at the authoritative policy in `rammp-interfaces-ros2`.
