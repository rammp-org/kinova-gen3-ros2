# Arm control panel: a web page on the Jetson that exercises the arm

Date: 2026-11-28. Status: design approved 2026-11-28; handed off for planning and implementation.
Lives in: kinova-gen3-ros2 (new Python package next to `kinova_gen3_ros2`).

## Why

Testing the arm today means `ros2` CLI calls, one-off scripts, or the Kinova web app.
The web app is the worst of these: it takes the arm out of our driver's low-level control,
the driver reports a fault ("the base left low-level servoing"), and getting the arm back
needs a clear. We want one page that exercises most of what the arm node offers, and
hands control back and forth with the rest of the system without any of that.

## Goals

- Turn on the arm node, turn on the panel, open a browser: it works. The only hard
  dependency is the arm node (kinova-gen3-ros2).
- When other parts are running, the panel uses them: cuRobo (presets, planned moves,
  collision spheres and world), the orchestrator (who holds control), the recovery
  service (once the fault-recovery work lands).
- Everything goes through the arm node. The arm never leaves the driver's control.
- Light on the Jetson: one Python process, a few percent of one core.
- Styled with Alex's guide (https://github.com/alexchunlin/alex-style-guide, MIT).

## Non-goals

- An end-user UI. This is for the people testing the arm.
- Unplanned point-to-point moves. Without cuRobo the panel jogs only (Swapnil).
- Authentication, for now (see Constraints).
- Reading robot-specific config files (cuRobo yaml, deployment config). Everything comes
  from ROS at runtime.

## Anti-goals

- The panel affecting the driver's 1 kHz loop.
- The arm moving after the person stopped asking: a lost browser, a closed tab, a
  dropped message. Jog motion must stop on its own.
- Fighting another owner for control.
- A broken button for a missing dependency. Missing parts say so in one muted line.

## Approaches considered

1. **A small Python ROS node that also serves the page (picked, Swapnil).** The browser
   talks only to the node over one WebSocket; the node does the ROS work and owns the
   jog stream, the token and the e-stop messages.
1. A static page over the already-deployed Foxglove bridge. No new process, but the
   Humble bridge likely can't send action goals (all moves are actions), and jog
   setpoints would stream straight from the browser over Wi-Fi.
1. rosbridge plus roslibjs. Generic, but another service known for CPU cost, and all ROS
   and token handling moves into browser code.

**Collision model source.** (a) A small addition to cuRobo that publishes its spheres and
current world, used only if present; (b) reading cuRobo's config files. **(a)**, because
of the no-robot-specific-files goal, and because (b) misses runtime `set_world` changes.
Without cuRobo the panel shows the URDF's own collision geometry.

## Design

### Shape

- **Node** `arm_panel` (rclpy), new package `kinova_gen3_panel` in kinova-gen3-ros2,
  shipped in the same image as the arm node and started separately (its own launch file
  and a sheppy manifest alternative). It serves the static page and one WebSocket on a
  single port (8090 by default, a parameter).
- **Page** is static HTML/JS from the style guide's `web/` files, vendored with their
  fonts, three.js 0.170 and a URDF loader, so it works with no internet. Dark mode.
- **Protocol** between page and node is small JSON messages: the node sends state (about
  20 Hz) and events; the page sends commands. The node never forwards raw ROS messages.

### Feature discovery

The node checks for the topics, services and actions it uses at startup and every few
seconds. The page shows each feature as available or as one muted line ("cuRobo isn't
running").

| Feature                                                                         | Needs                                                  |
| ------------------------------------------------------------------------------- | ------------------------------------------------------ |
| Live data, jog, modes, gripper, clear faults, e-stop, control handoff, 3D model | arm node                                               |
| Recover joint limits                                                            | `/recover_joint_limits` (fault-recovery work)          |
| Owner names in the control bar                                                  | orchestrator, if `/control_status` doesn't already say |
| Presets, planned moves (`go_to_preset`, `go_to_joint_config`, `go_to_ee_pose`)  | cuRobo                                                 |
| Collision spheres and world overlay                                             | cuRobo's new collision-model topic                     |

### Control handoff

- The header always shows who has control (from `/control_status`): Panel, the
  orchestrator and its engine, someone else, or nobody.
- The panel takes control (`/acquire_control`) only on the first action that commands
  the arm. If someone else holds it, it asks first: "fridge_peering has the arm. Take
  it? Its arm motion stops." The panel seizes **the arm only** (Swapnil): it never talks to
  the orchestrator, so it stays orchestrator-agnostic. A running engine keeps its base and
  UI and may take the arm back. If it does, the rule below applies.
- It gives control back (`/release_control`) on **Release**, after 60 s with no command,
  and when the controlling browser disconnects. Releasing doesn't move the arm.
- If another owner takes control (the `generation` bumps), the panel stops, says who took
  it, and doesn't take it back.
- One browser at a time controls; other open pages are view-only, with a "Take over"
  button that asks first (my call).
- Deployment runs `arbitration_mode: disabled`, so the driver doesn't enforce this; the
  panel follows the rules anyway, and the page says when arbitration is off.

### Jogging

- **End effector:** hold-to-move buttons and keys for ±x/y/z and ±roll/pitch/yaw, in the
  `arm_mount` frame or the tool frame (the node rotates tool-frame commands using
  `/ee_state`). Streams `ee_twist`, or `ee_twist_impedance` in impedance mode.
- **Joints:** hold-to-move per joint through the joint velocity stream (or its impedance
  variant).
- **Speed:** a slider within fixed caps (my call: 0.10 m/s, 0.5 rad/s, 0.3 rad/s per
  joint). The driver's global speed scale, joint limits and contact detection still apply.
- **Stopping:** the page sends "held" about 20 Hz while a button or key is down. The node
  streams at 50 Hz and sends zero when it hasn't heard "held" for 200 ms, then closes the
  stream after a short idle. The stream's own `timeout_s` (0.2 s) backs this up if the
  node itself stalls.

### Speed scale and contact sensitivity

A slider for the driver's global speed scale (lowering needs no token; raising needs
control), and a selector for the contact profile (`sensitive`, `default`, `loose`) through
`/set_contact_thresholds`. Added from the builder check because "exercise most of the
arm" covers them. Pose and torque streams and custom gains stay out.

### Control modes

A mode selector, applied to the next jog or planned move: position, or impedance with the
`soft`/`medium`/`stiff` gain profiles. The panel never touches the arm's Kinova servoing
mode; mode is a property of each stream or goal, so switching is just the next command.

### Fault handling

- **Clear faults** calls `/clear_faults`, shown with the `Arm link` and `Contact detection` state and the driver's reason text.
- **Recover joint limits** calls `/recover_joint_limits` when that service exists.

### E-stop

- A large button, always visible, plus the Escape key. It works without control.
- Source name `arm_panel`. Pressed: the node publishes `ENGAGED` on `/estop` every 100 ms
  (best-effort, `rammp_common_interfaces/EStop`).
- Releasing on the panel: the node answers the clearer's clear attempt targeted at
  `arm_panel` with `NOT_ENGAGED` (the HMI's rules in pace-hmi-fw `docs/plans/estop.md`
  §4). It releases on its own (sending `NOT_ENGAGED` itself, which the arm accepts) only
  when it has seen no message from the clearer on `/estop` in the last second, i.e. on
  dojo. On the chair, release goes through the HMI. (My call, from the builder check.)
- **To check on the chair (attended):** whether ROS `/estop` reaches the MIB at all,
  whether the MIB watches `arm_panel` after its first press (which would latch the chair
  again once the panel goes quiet), and whether a clear attempt can be started today
  (pace-hmi-fw `docs/plans/estop.md` §8 leaves the trigger open).
- **Stop only when pressed (Swapnil).** The node sends nothing while not pressed, so it is
  never a watched source and closing the panel never stops the robot. Losing the browser
  still stops anything the panel started (jogs end, the panel's goals are cancelled).

### Live data

Tiles for joint angles, velocities and torques, end-effector pose and wrench, gripper
position and effort, speed scale, control owner. Charts of joint torque and end-effector
force over the last 10 s. A table of every `/diagnostics` task with its level and message.
The 3D view draws the arm from `/arm/robot_description` (mesh files served by the node
from their ROS packages), moving with `/joint_states`, with a toggle for the URDF's
collision geometry.

### Planned moves (cuRobo present)

- Presets (`home`, `rest`, and any others the arm node offers) through `go_to_preset`.
- Joint targets (typed angles, or "current pose" as a start) through `go_to_joint_config`.
- End-effector targets (typed pose, or offsets from the current pose) through
  `go_to_ee_pose`.
- Each shows the goal's progress and result, and has Cancel.

### cuRobo addition (RAMMP-CuRobo, separate small PR)

A latched topic `~/collision_model` (`std_msgs/String`, JSON) with the robot's spheres
(link name, centre in the link frame, radius) and the current world obstacles (type,
pose, size), republished whenever the world changes. JSON in a string avoids new message
types and an interfaces release. The panel draws the spheres on the matching links of its
URDF view and the obstacles in the `arm_mount` frame.

## Constraints

- No authentication, and the default bind is all interfaces, including Tailscale, which
  must work. The Jetson is sometimes on shared Wi-Fi, so anyone on that network who can
  reach the port can move the arm. Swapnil accepts this for now ("keep it open"); revisit
  before the panel is used outside the team. The bind address is a parameter.
- It must not disturb the driver: measure the driver's cycle timing (p50/p99/p99.9/max,
  overruns) on the Jetson with and without the panel open and jogging.
- Depends only on `rammp_arm_interfaces`, `rammp_common_interfaces` and standard
  messages. cuRobo and orchestrator interfaces are imported only if installed.
- Real-arm testing is attended; each motion batch confirmed first.

## Done when

- With only the arm node running (sim or real), the page loads offline, shows live data
  and the 3D model, jogs the end effector and joints in both modes, clears faults,
  e-stops and releases (release checked on dojo; the chair's checks are listed under
  E-stop), and hands control back.
- Jog stops within 200 ms of releasing a key, closing the tab, or pulling the network.
- With cuRobo running, presets and planned moves work and the collision overlay appears.
- Node CPU and driver timing numbers are recorded with the panel open.
- Docs: a page in `docs/` with its entry in `docs/_meta.js`.

## Left to the builder

- WebSocket/HTTP library (prefer the standard library or one small dependency already in
  the image), page layout within the style guide's rules, the URDF and mesh loaders.
- Exact message names in the page protocol.
- How the 3D view maps `package://` and `file://` mesh paths to HTTP.

## Later

- **Manual gain setting, for tuning impedance (Swapnil, 2026-11-28).** Per-joint `kq`,
  `zeta` and `torque_limit` (the driver's `kCustom` gains, `ImpedanceGains.PROFILE_CUSTOM`),
  validated by the driver and applied at the next stream open or goal; the page shows the
  driver's refusal text. Not in the first build. The node keeps the mode-to-gains mapping
  in one place so this slots in without a rewrite.
