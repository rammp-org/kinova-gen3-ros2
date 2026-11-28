# Guide: held-object stabilization

When the chair speeds up or brakes, a held cup sloshes. While the arm is holding
something and nothing else is using it, the arm node keeps the object's "up" pointed
against the measured acceleration, so the liquid stays level relative to the cup.
It runs by itself: no capability or orchestrator call starts it. Design:
`docs/superpowers/specs/2026-11-28-held-object-stabilization-design.md`.

## When it runs

All of these, checked every 5 ms:

| condition                                           | where it comes from                                                                      |
| --------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| `stabilize_when_holding` is true (the default)      | node parameter, live                                                                     |
| something is held                                   | `gripper.holding` not null in the orchestrator's world state, polled about once a second |
| it is armed                                         | the last owner released control normally (below)                                         |
| nobody has control of the arm                       | `/control_status`                                                                        |
| the arm link is running, no e-stop, no contact stop | the driver                                                                               |
| the base IMU is valid                               | the driver                                                                               |

**Arming.** The arm is also left with no owner after an e-stop release,
`/revoke_control`, `/clear_faults`, a reconnect or a node restart, and someone may
still have their hands on it. So the stabilizer is armed only by a normal
`/release_control` (the orchestrator does one after every action), and only once a
world-state answer requested after that release says something is held. Anything
else that leaves the arm without an owner disarms it, and so does every session
end, including one the stabilizer ends itself. It never starts moving on its own
right after a stop.

**No orchestrator, no stabilization.** If `/rammp_orchestrator/get_world_state`
isn't there, nothing is held and the node behaves exactly as it does without this
feature.

**Engines must write `gripper.holding`.** Nothing triggers stabilization until a
capability that picks something up writes `holding` on grasp and clears it on
release.

## What it does while it runs

1. Acquires control as `kinova_gen3_node/stabilizer`, switches contact detection to
   `PROFILE_LOOSE` (detection stays on; the momentum observer doesn't model the
   chair's acceleration), and opens an `ee_pose_impedance` stream at the session's
   default gains (`medium`).
1. Records the gripper's position, held for the whole session, and which direction
   of the object currently points up. The grasp doesn't matter.
1. Every 5 ms, computes `up = -a/|a|` from the base IMU (lightly filtered, in
   `arm_mount` through the URDF's mount rotation) and turns the object toward it:
   a PD law on the tilt error plus the chair's own tilt rate from the gyro (Kp 8,
   Kd 1, April's gains). Never yaw.
1. Limits: at most 25° from the start orientation (it holds at the limit and the
   diagnostics task WARNs) and at most 1.5 rad/s. The correction ramps in over
   0.5 s.

## How it stops

| what happens                                                  | what it does                                                             |
| ------------------------------------------------------------- | ------------------------------------------------------------------------ |
| anyone acquires control (capability, test panel, CLI)         | stops streaming at once and leaves the arm where it is, tilted up to 25° |
| e-stop, revoke, link drop, contact stop, core ends the stream | stops at once                                                            |
| nothing held, parameter set false, IMU invalid                | holds the last target for 0.5 s so the arm settles onto it, then closes  |

In every case it restores the contact profile it replaced (unless the new owner has
already chosen one), releases control if it still holds it, and stays disarmed until
the next normal release.

**Take control before moving the arm.** While the stream is open, a goal from
someone who never acquired is refused ("a stream owns the arm"), even with
`arbitration_mode: disabled`. `/acquire_control` first.

## Watching it

```sh
ros2 topic echo /diagnostics | grep -A12 Stabilization
ros2 topic echo --qos-reliability best_effort /arm/base_imu
ros2 param set /kinova_gen3_node stabilize_when_holding false
```

The `Stabilization` task reads `off`, `idle: nothing held`,
`idle: no world state (orchestrator not answering)`, `waiting: <condition>` or
`stabilizing (tilt x deg)`. While it holds the arm the summary says so. Its
KeyValues give `holds_arm`, `tilt_deg`, `at_limit`, `imu_valid` and `last_stop`, the
reason the last session ended.

## Not yet verified on the arm

- That the base IMU updates in low-level servoing, its axes relative to
  `arm_base_link`, and the sign of `up = -a/|a|` (`apps/base_imu_check` in the
  driver).
- The gains, and whether `PROFILE_LOOSE` still trips under hard braking.
