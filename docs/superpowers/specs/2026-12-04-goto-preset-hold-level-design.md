# GoToPreset HOLD_LEVEL — carry a held object to a preset without tipping it (design)

**Date:** 2026-12-04
**Status:** Approved 2026-12-04, implemented.
**Repos:** `rammp-interfaces-ros2` (`GoToPreset.action`), `RAMMP-CuRobo` (`PlanToJoints.action`, the planner),
`kinova-gen3-ros2` (this repo: `GoToPresetServer`, `CuroboPlanClient`). Builds on RAMMP-CuRobo#83
(`preferred_joints`, closes RAMMP-CuRobo#81).

## Why

While the arm holds the food container it has to go home. The container is grasped from the side, so
at home the gripper must be rolled about 90 degrees from the home preset, and the container must stay
level the whole way. Today there is no good way to do that:

1. **No preset fits.** `home` has the gripper unrolled; a hand-made "home, joint 7 -90 deg" preset
   only fits this one grasp.
1. **GoToPreset cannot hold anything.** It plans in joint space (`PlanToJoints`), and cuRobo's
   joint-space planner applies no pose cost, so a hold cannot reach it.
1. **GoToEEPose with HOLD_LEVEL lands the arm sticking out.** cuRobo's goal IK always prefers the
   solution nearest the start, so a carry from a reach to home's tool pose ends on a different elbow
   branch (gen_1_5, 2026-12-02: joint 1 at 70-78 deg where home is 27 deg; RAMMP-CuRobo#81).

## What it does

`GoToPreset` gains `orientation_hold`. With `HOLD_LEVEL`, the move goes to the preset's **tool
position and arm shape**, keeps the tool's **tilt as it is at the start** for the whole motion, and
lets the wrist roll to whatever keeps that tilt. "Home with the container" then needs no preset of
its own: the rolled-wrist home is worked out per call.

**Consequence callers must know:** under `HOLD_LEVEL` the final joints are **not** the preset's.
Joints 1-4 (the arm's shape) end near the preset; the wrist does not. The tool position is the
preset's; the tool orientation is the start's tilt, turned so the gripper's approach direction
points where the preset's does.

### Goals

- One call: `GoToPreset(preset_name="home", orientation_hold=HOLD_LEVEL)` from any level grasp.
- The arm ends in the preset's shape (not sticking out), for any grasp roll, without per-grasp presets.
- Tilt held along the whole path, verified, exactly as GoToEEPose's HOLD_LEVEL is.

### Non-goals

- `HOLD_FIXED` on a preset (it would have to end at the start's full orientation AND the preset's
  pose; refused, see Interfaces).
- Making a tilted object level. HOLD_LEVEL keeps the start's tilt; it never creates level
  (unchanged from GoToEEPose's contract).
- Gravity from the base IMU. "Level" is level with `arm_mount`, as everywhere else.

### Anti-goals (failure even if it "works")

- A held move that silently ends far from the preset's shape. It is refused instead (the guard in
  Planner step 3), so success always means "in the preset's shape".
- A held move that quietly falls back to an unheld one. Any failure to hold is a refusal.
- Any change to `GoToPreset` without `orientation_hold`: HOLD_NONE must stay byte-for-byte today's
  behaviour (same planner call, same result).

## Approaches considered

1. **Hand-made "rotated" presets + a hold on joint-space planning.** Rejected: cuRobo 0.7.8's
   joint-space planner cannot take a pose cost, and a rotated preset per grasp is the problem, not a fix.
1. **cuRobo public API only (no private override).** Spiked on snorlax 2026-12-03. A goal for an elbow
   link (`plan_single(link_poses=...)`) pinned the arm shape exactly (33/35 HOLD_LEVEL carries, every
   success on home's branch). Rejected because cuRobo silently reuses the last link goal on every call
   that omits one (warm-up records one), so ordinary plans break in the same instance; it needs a
   second MotionGen instance (startup, GPU memory, world sync). The user ruled that out.
1. **#83's `preferred_joints` (private-method override) + a public-IK goal-selection step (chosen).**
   #83 alone is not enough: steering toward the plain preset (wrist unrolled) leaves cuRobo's best IK
   answer ~32 deg off on the arm joints (spike, 2026-12-03). Picking the goal configuration ourselves
   from cuRobo's top-K public-IK answers, nearest the preset on joints 1-4, landed 2.9 deg from the
   hand-made "home, joint 7 -90 deg" configuration; #83 then holds the plan to it.

## Design

### Interfaces

**`rammp_arm_interfaces/action/GoToPreset.action`** — append at the end of the goal (MINOR under the
Humble + Cyclone carve-out; an older client's goal reads as HOLD_NONE):

```
uint8 HOLD_NONE=0
uint8 HOLD_LEVEL=1
uint8 orientation_hold 0
```

Values match `GoToEEPose`'s constants. `HOLD_FIXED` (2) is deliberately not defined here; any value
other than 0 or 1 is refused at goal acceptance. The existing comment "No orientation_hold here on
purpose" is replaced by the semantics above (final joints are not the preset's; tilt is the start's).

**`rammp_curobo_interfaces/action/PlanToJoints.action`** — append `uint8 hold 0` with the same
constants and refusal rule as `PlanToPose` (unknown value fails the goal; never read as HOLD_NONE).
`HOLD_FIXED` fails with `invalid constraint`. Same MINOR carve-out.

### Planner (`RAMMP-CuRobo`, `CuRoboPlanner.plan_to_joints(q_goal, start, method=None, hold=None)`)

`hold` None/HOLD_NONE: unchanged. `HOLD_LEVEL`:

1. **Target pose.** Position = FK of the preset (the robot's `ee_link`, raw — no tool correction,
   since it comes from FK). Orientation = the start's FK orientation turned about `arm_mount` Z so its
   **approach axis** (tool Z) points where the preset's does in the horizontal plane. If either
   approach axis is within ~17 deg of vertical (horizontal projection \< 0.3), there is no heading to
   match; then turn by `theta = atan2(M01 - M10, M00 + M11)`, `M = R_start R_preset^T` (closest whole
   orientation). Validation showed the whole-orientation rule is wrong for the main case: with the
   gripper rolled 90 deg it trades approach direction for finger direction, and the arm then ends
   ~33 deg from the preset's shape. The target's tilt equals the start's by construction, so the
   existing start-vs-goal hold check always passes.
1. **Goal configuration.** `ik_solver.solve_single(target, retract_config=preset, seed_config=preset, return_seeds=K)` (public API), `K = min(128, num_ik_seeds)` (cuRobo's default
   is 32 seeds; gen_1_5 runs 512). Of the successful solutions, the one with the smallest
   largest-difference on joints 1-4 from the preset (continuous joints modulo 2\*pi); among those
   within 1 deg of it, the one nearest the preset on all joints (two wrist-flipped solutions share
   joints 1-4 exactly and otherwise tie). None successful: fail `IK_FAIL`, "the preset's tool position
   is not reachable at the start's tilt".
1. **Guard.** If the chosen configuration's joints 1-4 are more than `max_preset_shape_deg` from the
   preset (planner parameter, starting value **20 deg**), fail `PRESET_SHAPE` with both numbers: the
   preset cannot be reached in its own shape at this tilt, and a silent "sticking out" end is the
   failure this feature exists to prevent. Tune it on the arm: raise it if a held move you would
   accept is refused, lower it if one ends visibly out of shape.
1. **Plan.** `plan_to_pose(target, start, apply_tool_correction=False, constraint=HOLD_LEVEL, preferred=<goal configuration>, preferred_exact=True)` — #83's path, so its winding rule, the
   hold verification (`CONSTRAINT_VIOLATED`), the 2\*pi-branch check and the result fields all apply.
   `preferred_exact` is a new keyword (library only, not on the action): every one of the goal IK's
   seeds is the preferred configuration, not just the first. Without it, the plan ended 57-59 deg
   from an exact preferred configuration on 3 of 4 tested starts (cuRobo's IK still returns other
   solutions as trajopt's goal candidates, and trajopt picks by its own cost). With it, every plan
   ended within 0.55 deg of it. Same call, same tensor shapes, so the CUDA graphs are unaffected.
1. **Result.** `goal_mismatch_rad` = how far the end landed from the step-2 configuration. The
   message adds the arm's distance from the preset (joints 1-4) and the wrist's, in degrees. Because
   of the guard, a successful held move is always within `max_preset_shape_deg` of the preset's shape;
   the node needs no new result field.

Step 2 runs before #83's override is installed and does not touch it. The "joints 1-4" rule is a
Gen3-family assumption (a 3-joint wrist); it is documented at the parameter, and lives only in this
path, not in `preferred_joints` generally.

**#83 changes before merge:** add `preferred_exact` (above); document that plain `preferred_joints`
is a nudge that can lose to trajopt even when the configuration is an exact solution (validation
below), and that it should at least be (near) an IK solution of the target pose. Optional (user's
call): move the override from instance-attribute shadowing to a `MotionGen` subclass.

### Arm node (`kinova-gen3-ros2`, this repo)

- `GoToPresetServer::validate`: accept `HOLD_NONE` and `HOLD_LEVEL`; refuse anything else with the
  value and the accepted ones (as `GoToEEPoseServer` does).
- `GoToPresetServer::start_plan`: pass `goal.orientation_hold` to `plan_to_joints`.
- `CuroboPlanClient::plan_to_joints(target, start, hold, on_fb, on_done)`: set `goal.hold` via a separate
  `to_planner_joints()` (`to_planner()` maps `HOLD_FIXED`, which `PlanToJoints` lacks; this one
  refuses it and unknown values).
- Nothing gates on `goal_mismatch_rad` or compares final joints to the preset
  (`planned_move_server.h`), so a held move that ends with a rolled wrist executes and settles as
  any other. Verified 2026-12-04.
- Docs: `docs/guide-goto-actions.md` section for the held preset move.

### Release order

interfaces → #83 merged (with its doc change) → planner change → node. Node CI pairs same-named branches
for the interfaces and driver repos only. `rammp_curobo_interfaces` comes from the
`kinova_gen3.repos` pin, so the node merges only after a RAMMP-CuRobo release and a pin bump.

## Testing

- **Planner, CPU:** the heading rule (approach axes aligned, tilt preserved exactly, the near-vertical
  fallback); the joints-1-4 selection and its wrist-flip tie-break; the guard; K capped at
  `num_ik_seeds`; HOLD_FIXED and unknown `hold` refused; HOLD_NONE path unchanged.
- **Planner, GPU (snorlax / desktop):** the example robot's carry to its retract preset under
  HOLD_LEVEL ends within a few degrees of the preset on joints 1-4 and passes the hold verification;
  `preferred_exact` ends within 1 deg of the preferred configuration where plain `preferred` does not
  (one of the validation starts as a fixture); a start whose tilt makes the preset's position
  unreachable fails `IK_FAIL`, one that needs another shape fails `PRESET_SHAPE`.
  Deviation: GPU unit tests for `IK_FAIL` / `PRESET_SHAPE` were not added (no robust natural
  start); the CPU tests and the end-to-end run cover them.
- **Node:** `goto_preset_integration_test` — hold forwarded to the fake planner; HOLD_FIXED and
  unknown values rejected at acceptance; HOLD_NONE goal identical to today's.
- **On the arm (attended):** gen_1_5, grab the container, `GoToPreset home HOLD_LEVEL`; video plus
  `/ee_state` tilt over the move.

## Validation (offline, snorlax, 2026-12-03/04)

Deployed planner image (`rammp-curobo:nightly`) with #83's `core/` (d8c4923) over it, gen_1_5's robot
data and live URDF, `--network none`; no arm. The algorithm above as a prototype outside the planner
(`preferred_exact` by monkeypatching #83's override). 31 starts: #83's 7 (2 recorded on the robot, 5
lifted from logged grasps) and 24 generated grasps around the reach — 16 sideways (the container
grasp) and 8 "cup" grasps (approach horizontal, fingers vertical). 3 plans per start and preset.
Every successful trajectory's tilt was re-measured by FK at every point, independently of the
planner's own check.

| to `home`                                   | succeeded                       | arm ends from home's shape           | path tilt (max)   | plan time (median / max) |
| ------------------------------------------- | ------------------------------- | ------------------------------------ | ----------------- | ------------------------ |
| **this design**, sideways grasps            | 66/69 (3 `CONSTRAINT_VIOLATED`) | 3.0 deg, every plan                  | 1.4 deg           | 0.83 / 1.31 s            |
| **this design**, cup grasps                 | 24/24                           | 29 deg (refused by the 20 deg guard) | 1.4 deg           | 0.84 / 0.87 s            |
| today: `GoToPreset` (no hold)               | 29/31                           | 0                                    | **88 deg median** | —                        |
| today: `GoToEEPose` HOLD_LEVEL, same target | 31/31                           | **73 deg median** (up to 251)        | held              | —                        |

- Every success ended within 0.55 deg of its step-2 configuration, at the target position (0.0 mm)
  and with 0.0 deg of tilt change. On #83's 7 starts the end is 3 deg from #83's hand-made "home,
  joint 7 -90 deg", the configuration that started this.
- Step 2 (public IK, 128 answers) took 0.12-0.18 s; a full held move plans in under 1.4 s.
- Cup grasps: home's tool position at a horizontal approach needs a different arm shape (29 deg on
  joints 1-4), so the guard refuses them. If those should be served, the target position would have
  to be the preset's wrist, not its tool (see Open questions).
- `rest` (the node's default) is not a held-carry destination: sideways grasps need a 57 deg shape
  change (all refused by the guard) and cup grasps cannot reach it at all (`IK_FAIL`).
- Sequence independence: the same start and target planned after a plain pose plan, after
  `plan_to_joints`, after the step-2 IK and after an explicit reset all ended in the same place.

Scripts and logs: `/tmp/preset-hold-val` locally, `~/claude-scratch/preset-hold-val` on snorlax
(`validate.py`, `exp.py`, `pin.py`, `out/rows.json`).

## Open questions (the user's)

1. **#83's override as a subclass?** Same coupling to cuRobo, no runtime swap. Not required.
1. **Cup-style grasps to a preset.** Refuse them (as designed, 20 deg guard), or define the target
   position as the preset's wrist instead of its tool so the arm keeps the preset's shape and the
   tool ends a few cm from the preset's tool position.

## Left to the builder

- Exact message wording; where K lives in `planner.yaml` (default 128).
- Whether step 1's target is also offered as `PlanToPose` debugging output (not required).
