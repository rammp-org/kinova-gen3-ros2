# Held-object stabilization: keep a held cup steady while the chair speeds up and brakes

Date: 2026-11-28. Status: design approved 2026-11-28; handed off for planning and implementation.
Lives in: kinova-gen3-ros2 (inside the arm node), plus a small driver change to expose the
arm base IMU. Takes over rammp-org/rammp-deployments#6 (was assigned to alexchunlin).
Reverses kinova-gen3-ros2#26's "the stabilizer must not live in this repo" (Swapnil).

## Why

The April demo (Demo-Software, PR #148) had a cup stabilizer: when the chair sped up or
braked, the arm tilted the cup against the acceleration so it didn't slosh. The new stack
has no equivalent. For the December demo we want the same thing, kept very simple:
whenever the arm is holding something and no capability is using the arm, it stabilizes
by itself.

## Goals

- Protect a held object against the chair **speeding up and braking** (and, as a side
  effect, tilting): the object's "up" stays pointed against the measured acceleration.
- Automatic: runs when something is held and nobody has control of the arm; stops the
  moment anyone takes the arm.
- Compliant: holds the arm in impedance, so a bump on the cup or arm gives (Swapnil).
- Very simple. Orientation only; the gripper's position is held where it was.

## Non-goals

- Anything smarter than April's law (feedforward from base odometry, slosh models,
  position compensation).
- Stabilizing while a capability moves the arm.
- Deciding "holding" from the gripper; the orchestrator's world state is the source.
- The orchestrator starting or stopping it (Swapnil: "not sure we want the orchestrator
  deciding").

## Anti-goals

- A jolt when stabilization starts or stops.
- Stabilization fighting a capability, the test panel or an operator for the arm.
- Any change to the driver's control loop. The driver change is IMU pass-through only.
- The arm node failing, or behaving differently, when the orchestrator isn't running.

## What April did (the reference)

`Demo-Software` `origin/dev`, `cup_stabilizer.py` and `arm_driver.py:129-132, 288-329`:
`up = -a/|a|` from the arm base IMU's raw acceleration (raw on purpose, so it also damps
vibration); error = tool Y axis minus `up`; roll/pitch rate = `Kp·err + Kd·gyro` with
Kp = 8, Kd = 1, at 40 Hz; yaw rate and linear velocity zero; gyro bias calibrated with the
arm still before use. Sent as a Kinova high-level twist, which is where its 150-200 ms
lag came from (rammp-deployments#6).

## Approaches considered

**IMU source.** (a) Arm base IMU passed through by the driver; (b) wrist OAK camera IMU,
off by a deployment flag, no driver change, but it rides on the tool and needs the camera;
(c) the MIB's BNO055, firmware work on someone else's code. **Picked (a)** (Swapnil): the
setup April proved, fixed to the chair, always present with the arm. A small driver change.

**Where it runs.** (1) In the driver core as a new control mode, or a plugin slot in the
1 kHz loop; (2) a separate ROS node streaming over topics; (3) inside the arm node
(kinova-gen3-ros2), calling the core's streaming interface directly. **Picked (3)**
(Swapnil): ships with the ROS 2 code, no driver control-loop change, no DDS hop.

**Who decides when it runs.** (a) The orchestrator starts it and grants it control;
(b) it watches the orchestrator's world state and `/control_status` and takes the arm
itself when free. **Picked (b)** (Swapnil). It needs no orchestrator change.

**Mode.** Position (stiff, precise) or impedance (gives on contact, slightly laggier).
**Picked impedance** (Swapnil).

## Design

### Driver: expose the arm base IMU (kinova-gen3-driver)

- `JointFeedback` gains the base IMU: linear acceleration (m/s², 3) and angular velocity
  (rad/s, 3), in the arm base frame, plus a "valid" flag. `KortexTransport::fill_feedback`
  already reads `fb_.base()`; it copies the six IMU values there, converting units at
  that boundary (KORTEX reports angular velocity in deg/s). `SimTransport` fills them with
  a plausible at-rest value (gravity along the base's up axis) and lets tests inject
  values.
- Plain fixed-size fields: no allocation, nothing new in `compute` or the executor cycle.
  `rt_safety_test` stays green; the benchmark is compared before/after (p50/p99/p99.9/max,
  overruns).
- **First task in the plan, on the arm:** confirm the `fb_.base()` IMU fields are live and
  update every cycle in low-level servoing (April read them in high-level control). If
  they're dead or stale, stop and ask Swapnil before building anything else; the wrist
  OAK IMU is the known fallback, but switching to it is his call.
- Check on the arm which way the IMU's axes point relative to the base link; the April
  code assumed they match, which nobody verified. Record it in the driver docs.

### Arm node: publish the IMU (kinova-gen3-ros2)

- `/arm/base_imu` (`sensor_msgs/Imu`, best-effort), at ~200 Hz, `frame_id` the arm's base
  link, orientation marked unknown (covariance\[0\] = -1). Useful on its own (logging,
  tuning) and for the stabilizer's bias check.

### The stabilizer (kinova-gen3-ros2, inside the arm node, C++)

**Runs when** all of these hold:

- the `stabilize_when_holding` parameter is true (default true, my call);
- the orchestrator's world state says something is held: `gripper.holding` is not null,
  any object (Swapnil; no allow-list), read by polling
  `/rammp_orchestrator/get_world_state` about once a second;
- nobody has control of the arm (`/control_status` shows no owner);
- the arm link is `running`, no contact stop is latched, no e-stop is engaged.

If the orchestrator's service isn't there, the "held" condition is false and stabilization
stays off; the arm node behaves exactly as today. The orchestrator interfaces package is
already in the base image (interfaces v2.1.0 and later), so this adds a build dependency
but no image change.

**Taking and giving up the arm.** When the conditions hold, it acquires control and opens
an `ee_pose_impedance` stream through the core's streaming interface (in-process; the
same path `stream_server.cpp` uses). The moment anyone else takes the arm (the control
`generation` bumps) or a condition stops holding, it stops streaming, closes its session,
releases control if it still holds it, and doesn't take the arm back until the arm is free
again and the conditions hold anew. This is the test panel's rule too.

**When it may start (arming).** "Free" alone isn't enough: the arm is also left with no
owner after an e-stop release, `/revoke_control`, `/clear_faults` (someone may still have
their hands on the arm), a link reconnect, or a node restart. The stabilizer is **armed
only when an owner releases control normally** (`/release_control`, as the orchestrator
does after every action) while something is held. Anything else that leaves the arm
without an owner (e-stop, revoke, clear, reconnect, startup, someone else taking the arm)
disarms it until the next normal release. So it never starts moving on its own right
after a stop. (My call, from the builder check.)

**The law** (April's, on a pose stream):

- On start, record the gripper's current position (held for the whole session) and which
  tool-frame direction currently points opposite to the low-passed acceleration
  ("object up"). Recording it means the grasp doesn't matter; April hard-coded tool Y.
- Each tick (~200 Hz, a normal thread, never the 1 kHz loop): `up = -a/|a|` from the IMU
  acceleration (raw, as April, possibly lightly filtered; builder's call), expressed in
  `arm_mount` through the fixed base-to-mount transform (the arm is mounted tilted 30°;
  the transform comes from the URDF). Rotate the target orientation so "object up" moves
  toward `up` with a PD law on the tilt error and the gyro rate; no yaw change.
- Stream the pose: held position, corrected orientation.
- **Limits** (my calls): the target tilts at most 25° from the start orientation and at
  most 1.5 rad/s; beyond the tilt limit it holds at the limit. The correction ramps in
  over 0.5 s at start and the session ends by easing back to the last target, so starting
  and stopping never jolt the cup.

**Hand-off orientation.** When something takes the arm mid-correction, the stream stops
at once, possibly with the cup tilted (at most 25°). Accepted: the next capability plans
from wherever the arm is, and with the chair still the target is the start orientation
anyway. (My call.)

**Contact detection.** The momentum observer doesn't model the chair's acceleration, so
braking plus wrist corrections with a payload may trip it, and a trip ends stabilization
just when it's needed. While it holds the arm, the stabilizer switches to
`PROFILE_LOOSE` (it holds the token, so it can) and restores the previous profile when it
lets go. Detection stays on. Verify on the chair whether even `loose` trips under hard
braking. (My call, flag it if you'd rather keep `default`.)

**Gains.** The default impedance profile (`medium`) unless tuning says otherwise; PD gains
start from April's (Kp 8, Kd 1) and are tuned on the arm. Manual gain tuning in the test
panel is queued as a later panel feature.

**Reporting.** A `Stabilization` diagnostics task: OK `idle` / `waiting: <which condition>`
/ `stabilizing (tilt x°)`; WARN when at the tilt limit or when the IMU is invalid.

## Dependencies outside this work

- **Engines must write `gripper.holding`.** On rammp-kitchen-capability-engines dev, only
  box_opening writes it (a lid, after a failed run, so that case will trigger
  stabilization). No December capability writes a held cup yet, so until engines that
  pick things up write `holding` on grasp and clear it on release, stabilization never
  triggers. That's a change in those engines (not ours); list it in the PR.
- **Anything that moves the arm takes control first** (Swapnil). December runs
  `arbitration_mode: disabled`, so commands that never acquire are allowed, but while the
  stabilizer's stream is open the driver refuses every other goal ("a stream owns the
  arm"). The orchestrator, the test panel and orchestrator-run engines already acquire;
  CLI calls and standalone engine runs must too. No driver change: the `Stabilization`
  diagnostics task says it holds the arm, so a refused command is easy to explain. Note
  this rule in `docs/interface.md`.

## Constraints

- Driver change limited to IMU pass-through: no change to `compute` or the executor
  cycle; RT contract measured, not assumed.
- The arm node's stabilizer thread must not block the node's other work (goals, streams,
  diagnostics); the world-state poll is asynchronous.
- On the real arm, every test is attended and each motion batch is confirmed first
  (what, speed, mode). Start with the chair still and a cup of water held by hand nearby.

## Done when

- **Sim:** driver gtest that IMU values flow from the transport to feedback; arm-node tests
  with a fake world state and injected IMU: it starts only when held + free + healthy;
  stops at once when control is taken and doesn't retake; tilt and rate limits hold; start
  and stop are smooth (no step in the target); with no orchestrator it stays off.
- **RT:** `rt_safety_test` green; benchmark before/after recorded.
- **On the chair, attended:** IMU axes verified; holding a cup, the chair accelerates and
  brakes and the cup tilts against it; a capability starting takes the arm cleanly; the
  test panel taking the arm stops it.
- Docs: `docs/interface.md` (new topic, diagnostics task, parameter) and a guide page.

## Left to the builder

- Filtering of the acceleration, the exact PD form on SO(3), the tick rate (~200 Hz).
- Gyro bias handling (April calibrated with the arm still; a running estimate while the
  chair is still is fine).
- How the stabilizer is wired into the arm node (thread, timers), within the constraints.
