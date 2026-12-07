# Arm control panel

The arm control panel is a web page, served by a small ROS 2 node on the Jetson, for
exercising the arm: live data, a 3D model, jogging, planned moves, the gripper, fault
clearing and an e-stop. It is for the people testing the arm. It is not an end-user UI.

Everything goes through the arm node (`kinova_gen3_node`), so the arm never leaves the
driver's control and the driver never reports "the base left low-level servoing", which
the Kinova web app causes. The only hard dependency is the arm node. cuRobo, when it
runs, adds presets, planned moves and the collision overlay.

The package is `kinova_gen3_panel`, in this repo next to `kinova_gen3_ros2`, and ships in
the same image. The page is static and vendored (fonts, three.js, URDF loader), so it
loads with no internet.

## Starting it

Next to the arm node:

```bash
ros2 launch kinova_gen3_panel panel.launch.py              # port 8090, all interfaces
ros2 launch kinova_gen3_panel panel.launch.py port:=8191 host:=127.0.0.1
```

Then open `http://<jetson>:8090/`.

With sheppy: a companion draft PR to `rammp-deployments` (branch `feat/arm-panel`) adds
the node as `arm_panel`, with a `kinova_gen3_panel_nightly` alternative. Until it merges,
the manifest does not have it. No profile selects it: start it from the sheppy TUI.
Running `sheppy up` again stops it. This repo's own fragment is
`rammp-alternative.panel.yaml` (the `arm_panel` service in `deploy/compose.yaml`, port
from `KINOVA_PANEL_PORT`).

### The port is open

There is no authentication. By default the panel binds every interface, Tailscale
included, so anyone who can reach the port can move the arm. The Jetson is sometimes on
shared Wi-Fi, which makes that anyone on that network. Pass `host:=127.0.0.1` (and tunnel
in) or the Tailscale address to narrow it.

The panel refuses (HTTP 403) a WebSocket upgrade whose `Origin` names another host or
port than the request's `Host`, so a page from another site, open in the tester's own
browser, cannot drive the arm. A client that sends no `Origin` (a script, `ws_client.py`,
`e2e_sim.py`) is let in: the check stops other web pages, not people on the network.

## What lights up when

The node checks the ROS graph at startup and every 3 s (`discovery_period_s`). A feature
whose parts are missing is greyed out with a one-line reason; nothing is a broken button.

| Feature                                                                           | Needs                                                     | Message when missing                                     |
| --------------------------------------------------------------------------------- | --------------------------------------------------------- | -------------------------------------------------------- |
| Live data, jog, modes, gripper, clear faults, e-stop, control handoff, 3D model   | the arm node (`/open_stream`, `/clear_faults`)            | "The arm node isn't running."                            |
| Recover joint limits                                                              | `/recover_joint_limits`                                   | "Joint-limit recovery isn't available on this arm node." |
| Presets and planned moves (`go_to_preset`, `go_to_joint_config`, `go_to_ee_pose`) | the cuRobo action server (`/rammp_curobo/plan_to_joints`) | "cuRobo isn't running."                                  |
| Collision spheres and world overlay                                               | the `/rammp_curobo/collision_model` topic                 | "cuRobo isn't publishing its collision model."           |

Without cuRobo the 3D view can still show the URDF's own collision geometry.

## Who has control

The header always shows who owns the arm, from `/control_status`.

- The panel takes control (`/acquire_control`) on the first command that commands the arm, not when the page opens.
- If another owner holds the arm, the panel asks first: "fridge_peering has the arm. Take
  it? Its arm motion stops." It seizes the arm only. It never talks to the orchestrator, so
  a running engine keeps its base and UI and may take the arm back.
- If another owner takes control (the `generation` changes), the panel stops, says who
  took it, and does not take it back.
- The panel gives control back on **Release**, after 60 s with no command
  (`idle_release_s`), and when the controlling browser disconnects. Releasing does not
  move the arm.
- One browser controls at a time. Other open pages are view-only, with a **Take over**
  button that asks first.

The deployment runs `arbitration_mode: disabled`, so the driver does not enforce
ownership. The panel follows the rules anyway, and the page says when arbitration is off.

## Jogging

Hold a button or key to move; let go to stop.

| Keys   | Motion          |
| ------ | --------------- |
| W / S  | +X / -X         |
| A / D  | +Y / -Y         |
| R / F  | +Z / -Z         |
| J / L  | +roll / -roll   |
| I / K  | +pitch / -pitch |
| U / O  | +yaw / -yaw     |
| Escape | e-stop          |

Joints are jogged with the per-joint buttons (J1 to J7), which have no keys.

- **Frame.** End-effector jogs are in the `arm_mount` frame or the tool frame. For the
  tool frame the node rotates the command using `/ee_state`.
- **Mode.** `position` streams `ee_twist` or `joint_velocity`. `soft`, `medium` and
  `stiff` stream the impedance variants with that gains profile. The mode applies to the
  next jog or planned move. The panel never changes the arm's Kinova servoing mode.
- **Speed.** The slider is a fraction of fixed caps: 0.10 m/s, 0.5 rad/s for
  end-effector rotation, and 0.3 rad/s per joint. The driver's global speed scale, joint
  limits and contact detection still apply on top.
- **After any stop**, an e-stop, a contact stop, or the arm closing the stream, release
  the key before jogging again. A key held through a stop stays stopped, and the page says
  "Release the key to jog again".

### Stopping

The page sends "held" every 50 ms while a button or key is down. The node streams setpoints
at 50 Hz and sends a zero setpoint when it has not heard "held" for 0.18 s
(`jog_deadman_s`), then closes the stream after 1 s idle (`jog_idle_close_s`). The stream's
own `timeout_s` of 0.2 s backs this up if the node itself stalls. Blur, a hidden tab and a
lost socket also stop the page's hold timer.

Measured in the sim, against the arm node's real stream handling, 10 trials for each of
12 mode and frame cases and each trigger, in both arbitration modes:

| Trigger                         | Time to the first all-zero setpoint               |
| ------------------------------- | ------------------------------------------------- |
| Key release                     | 2 ms or less (max 1.6 ms, enforced mode)          |
| Tab close                       | 2 ms or less (max 1.6 ms, enforced mode)          |
| Network loss (page goes silent) | 183 to 184 ms in 759 of 760 trials; one at 204 ms |

The 204 ms trial was in the first run and was not reproduced in 640 further trials, where
the panel's zero always went out within 184 ms of the last "held" it received. Its cause is
not found. The margin to 0.20 s is 16 ms, so a stall of that size in the panel process or in
delivery would cross it. Treat 0.20 s as a target that held in 759 of 760 trials, not as a
guarantee.

The sim arm does not move (its transport echoes state), so these times stop at the
setpoint. The time until the arm is standing still depends on the driver's deceleration
and is not measured yet. `kinova_gen3_panel/test/e2e_sim.py` measures it, but it moves the
arm: on the real arm run it only attended, with Swapnil confirming each motion batch,
filtered with `--cases`, `--modes` and `--trials` to one batch, one batch at a time.

### CPU and driver timing

Measured on muk, an x86 desktop (Ryzen Threadripper 9960X, 48 threads), with the sim
driver and no isolated core. This is a stand-in: the Jetson was offline, and its numbers
are pending. Absolute numbers do not carry over to the Jetson's slower cores, and the sim
loop has no arm comms. One 60 s run per phase, before the CPU fixes below:

| Phase                              | Panel CPU, mean / max (% of one core) | Driver cycle p50 / p99 / p99.9 / max (us) | Wake jitter p50 / p99 / p99.9 / max (us) | Overruns |
| ---------------------------------- | ------------------------------------- | ----------------------------------------- | ---------------------------------------- | -------- |
| Driver only                        | n/a                                   | 4.1 / 5.0 / 7.4 / 34.4                    | 0.0 / 0.0 / 0.0 / 0.1                    | 0        |
| + panel, no page                   | 6.4 / 8.0                             | 3.9 / 4.8 / 8.7 / 20.6                    | 0.0 / 0.0 / 0.0 / 32.2                   | 0        |
| + one WebSocket client receiving   | 6.8 / 9.0                             | 3.9 / 5.0 / 8.7 / 37.3                    | 0.0 / 0.0 / 0.0 / 4.9                    | 0        |
| + headless Chrome with the 3D view | 8.2 / 10.0                            | 4.8 / 8.3 / 12.3 / 44.3                   | 0.0 / 0.0 / 0.1 / 3.8                    | 0        |
| + a client jogging at 20 Hz        | 6.8 / 8.0                             | 3.9 / 4.9 / 8.4 / 14.1                    | 0.0 / 0.0 / 0.0 / 0.2                    | 0        |

The driver had no overruns, faults or comm timeouts in any phase. The Chrome phase's
slower cycles are likely host-wide load from software rendering (load average 10), not the
panel.

Since then the panel reads the arm's data topics (`/joint_states`, `/ee_state`,
`/gripper_state`, `/diagnostics`) only while a page is open, runs its 50 Hz jog timer only
while a stream is open, and spins one executor thread. Panel CPU on muk, sim driver and
panel in one container, 40 s each (`kinova_gen3_panel/scripts/measure_cpu.sh`):

| Panel                | Before, mean / max (% of one core) | After, mean / max (% of one core) |
| -------------------- | ---------------------------------- | --------------------------------- |
| No page              | 6.5 / 8.0                          | 0.3 / 1.0                         |
| One WebSocket client | 6.7 / 8.0                          | 3.4 / 4.0                         |

## E-stop

The e-stop button and Escape work from any browser, with or without control.

- The source name is `arm_panel`. While pressed, the node publishes `ENGAGED` on `/estop`
  every 100 ms (best-effort, `rammp_common_interfaces/EStop`). It stops anything the panel
  started and zeroes the jog at once (about 2 ms from the press).
- While not pressed the node sends nothing, so it is never a watched source. Closing the
  panel does not stop the robot. Losing the browser still stops what the panel started:
  jogs end and the panel's goals are cancelled.
- **Releasing on dojo.** When the node has heard nothing from the HMI (`mib`) on `/estop` in
  the last second, the panel releases itself: it sends `NOT_ENGAGED`, which the arm accepts.
  It sends `NOT_ENGAGED` for a further second and then goes quiet.
- **Releasing on the chair.** When `mib` is present, release goes through the HMI's clear
  handshake: the panel answers a clear attempt aimed at `arm_panel` with `NOT_ENGAGED`, and
  keeps sending `ENGAGED` until then.

Still to check on the chair, attended:

- whether ROS `/estop` reaches the MIB at all;
- whether the MIB watches `arm_panel` after its first press, which would latch the chair
  again once the panel goes quiet;
- whether a clear attempt can be started today (the HMI's `docs/plans/estop.md` section 8
  leaves the trigger open).

## Speed scale and contact profile

- **Speed scale** is the driver's global speed scale. Lowering it needs no control; raising
  it does.
- **Contact profile** is `sensitive`, `default` or `loose`, set through
  `/set_contact_thresholds`.

Pose and torque streams and custom gains are not in the panel.

## Planned moves

With cuRobo running, the panel offers:

- **Presets** (`home`, `rest` and any others the arm node offers) through `go_to_preset`.
- **Joint targets**, typed or started from "Use current", through `go_to_joint_config`.
- **End-effector targets**, as an absolute pose or an offset from the current pose, through
  `go_to_ee_pose`, with the orientation free, held level or held fixed.

Move speed is a fraction of the planner's maximum, 0 to 1 (default 0.3). One move runs at a
time, each shows its progress and result, and each has **Cancel**. See
[Planned moves](guide-goto-actions) for how the goals behave.

## Live data

- Tiles: joint angles, velocities and torques, end-effector pose and wrench, gripper
  position and effort, speed scale, control owner.
- Charts of joint torque (J1 to J4, J5 to J7) and end-effector force over the last 10 s.
- A table of every `/diagnostics` task with its level and message, and the `Arm link` and
  `Contact detection` state with the driver's reason text.
- The 3D view draws the arm from `/arm/robot_description` with the meshes served by the
  node from their ROS packages, moving with `/joint_states`. It can also show the URDF's
  collision geometry, and cuRobo's spheres and world obstacles when published.

Clear faults calls `/clear_faults`. Recover joint limits calls `/recover_joint_limits` when
that service exists.

## Parameters

Set them on the launch line, or with `--ros-args -p name:=value` when running the node
directly (`ros2 run kinova_gen3_panel arm_panel`). Only `port` and `host` are launch
arguments.

| Parameter                 | Default             | Meaning                                                                                                                                   |
| ------------------------- | ------------------- | ----------------------------------------------------------------------------------------------------------------------------------------- |
| `host`                    | `0.0.0.0`           | Address to bind. All interfaces by default.                                                                                               |
| `port`                    | `8090`              | HTTP and WebSocket port.                                                                                                                  |
| `jog_deadman_s`           | `0.18`              | Zero the jog when no "held" has arrived for this long.                                                                                    |
| `jog_idle_close_s`        | `1.0`               | Close the jog stream after this long idle.                                                                                                |
| `stream_timeout_s`        | `0.2`               | `timeout_s` of the streams the panel opens.                                                                                               |
| `idle_release_s`          | `60.0`              | Give control back after this long with no command.                                                                                        |
| `discovery_period_s`      | `3.0`               | How often the node re-checks the graph for features.                                                                                      |
| `arm_node`                | `/kinova_gen3_node` | Name of the arm node.                                                                                                                     |
| `gripper_closed_position` | `0.9`               | Where "Close gripper" closes to (0 open, 1 fully closed). 0.9 is where the foam pads meet on Snorlax; 1.0 squeezes them into the fingers. |

## The page protocol

One WebSocket (`/ws`), JSON messages with a `t` field. The node never forwards raw ROS
messages. The definitions and validation are in
`kinova_gen3_panel/kinova_gen3_panel/protocol.py`.

Node to page:

- `hello`: sent on connect; the page re-reads it on reconnect.
- `state`: about 20 Hz; joints, end effector, link, contact, control.
- `features`: what the graph supports, with the one-line reasons.
- `diag`: the `/diagnostics` table.
- `collision_model`: cuRobo's spheres and world, checked by the node.
- `confirm`: a question the page must answer before the node acts (taking the arm from
  another owner, taking over from another browser).
- `event`: a one-line message for the log.

Page to node:

- `jog`, `jog_stop`, `jog_speed`, `mode`: jogging.
- `estop`, `estop_release`: the e-stop. An `estop` is honoured whatever else the message
  holds.
- `take_control`, `release`, `takeover`: control handoff.
- `speed_scale`, `contact_profile`, `gripper`, `clear_faults`, `recover_joint_limits`:
  arm settings and faults.
- `goal`, `cancel_goal`: planned moves (`preset`, `joints` or `pose`).

## Later

**Manual gain setting**, for tuning impedance. Per-joint `kq`, `zeta` and `torque_limit`
(the driver's `kCustom` gains, `ImpedanceGains.PROFILE_CUSTOM`), validated by the driver
and applied at the next stream open or goal, with the driver's refusal text shown on the
page. Not built yet. The node keeps the mode-to-gains mapping in one place
(`kinova_gen3_panel/modes.py`) so this slots in without a rewrite.
