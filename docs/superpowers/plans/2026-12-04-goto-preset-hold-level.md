# GoToPreset HOLD_LEVEL Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `GoToPreset(preset_name, orientation_hold=HOLD_LEVEL)` carries a held object to a preset's arm
shape without changing its tilt, the wrist rolling to fit.

**Architecture:** One appended field on `GoToPreset` (interfaces) and on `PlanToJoints` (planner IDL). The
arm node validates and forwards it. The planner does the work: target pose from the preset's FK and the
start's tilt, goal configuration from cuRobo's public IK, a shape guard, then a held pose plan through
RAMMP-CuRobo#83's `preferred` override with every IK seed pinned to that configuration.

**Tech Stack:** ROS 2 Humble IDL; Python 3.10 + cuRobo 0.7.8 (planner); C++17 rclcpp_action + gtest (node).

**Spec:** `docs/superpowers/specs/2026-12-04-goto-preset-hold-level-design.md` (this repo). Read it first;
its *Validation* section is the evidence for every number below.

## Global Constraints

- One branch name in all three repos: `feature/preset-hold-level` (node CI pairs same-named branches).
- Fields are **appended at the end** of the goal with a default meaning today's behaviour (MINOR under the
  interfaces README's Cyclone carve-out). Never insert mid-struct.
- Constants: `HOLD_NONE=0`, `HOLD_LEVEL=1` only, on both `GoToPreset` and `PlanToJoints`. Neither defines
  `HOLD_FIXED`; 2 is just an unknown value there (refused), so `PlanToPose`'s numbering is never contradicted.
- Unknown hold values are refused, never read as HOLD_NONE (both the node and the planner).
- HOLD_NONE must leave today's code path untouched: same planner call, same result.
- Planner parameters (in `PLANNER_DEFAULTS["planner"]`): `held_preset_ik_answers: 128`,
  `max_preset_shape_deg: 20.0`. Effective K = `min(held_preset_ik_answers, num_ik_seeds or 32)`.
- Heading: approach (tool Z) axes aligned in the horizontal plane; fall back to the closest whole
  orientation when either axis's horizontal projection is \< 0.3.
- Goal-configuration choice: smallest largest-difference on joints 1-4 (continuous joints mod 2\*pi);
  among those within 1.0 deg of the best, the nearest on all joints.
- Planner failure statuses: `IK_FAIL` (no IK answer), `PRESET_SHAPE` (guard), `BAD_CONSTRAINT`
  (unknown hold, 2 included), plus everything `plan_to_pose` already returns.
- Nothing pushes to a remote, opens a PR or moves the arm without the user's OK.
- Node pre-commit runs mdformat on every `.md`; run `uvx pre-commit run --from-ref origin/dev --to-ref HEAD`
  before any push.

## Review Focus

1. **Start already in the preset's shape** (a second HOLD_LEVEL call right after the first): must succeed
   with a near-zero move, not fail IK or refuse. — test in Task 5.
1. **Start that is not level** (container held 20 deg tilted): the end keeps that same tilt; HOLD_LEVEL
   preserves, never levels. — test in Task 5.
1. **Approach axis vertical** (top-down grasp, or a preset whose tool points down): heading falls back,
   no NaN, tilt still exact. — test in Task 4.
1. **Continuous-joint winding**: an IK answer at joint 1 = -331 deg is the same as +29 deg for the
   selection and the guard. — test in Task 4.
1. **`num_ik_seeds` smaller than K** (example robot, cuRobo's 32): K is capped, no CUDA-graph crash. —
   test in Task 5.

## Working copies

- Node: this worktree, branch `feature/preset-hold-level` (from `origin/dev` e4de54a).
- Interfaces: `git -C /home/swapnil/atdev/rammp-interfaces-ros2 worktree add ~/orca/workspaces/rammp-interfaces-ros2/preset-hold-level -b feature/preset-hold-level origin/dev`
- Planner: `git -C /home/swapnil/atdev/RAMMP-CuRobo worktree add ~/orca/workspaces/RAMMP-CuRobo/preset-hold-level -b feature/preset-hold-level origin/feature/81-preferred-joints`
  (stacked on #83; Task 3's commit is the one to offer back to #83).

GPU tests run on snorlax with the hardware-loop skill: sync the planner worktree, then
`docker run --rm --runtime nvidia --network none -e RAMMP_CUROBO_GPU=1 -v $PWD:/src:ro -w /src ghcr.io/rammp-org/rammp-curobo:nightly python3 -m pytest /src/core/tests -q -p no:cacheprovider -k <expr>`
with `PYTHONPATH=/src/core`. CPU and node tests run locally per the repo's `make test`.

______________________________________________________________________

### Task 1: `GoToPreset.orientation_hold` (rammp-interfaces-ros2)

**Files:**

- Modify: `rammp_arm_interfaces/action/GoToPreset.action` (goal section, after `ImpedanceGains gains`)
- Modify: `README.md` (*Version history* → **Unreleased**; and the arm-actions paragraph that says
  GoToPreset has no hold)

**Interfaces:**

- Produces: `GoToPreset.Goal.HOLD_NONE=0`, `HOLD_LEVEL=1`, `uint8 orientation_hold 0`.

- [ ] **Step 1: Append the field.** Three lines at the very end of the goal section. Replace the comment
  "No orientation_hold here on purpose…" with the spec's semantics in 4-6 comment lines: HOLD_LEVEL keeps
  the start's tilt (it does not create level), ends in the preset's arm shape with the wrist rolled, so the
  final joints are not the preset's; HOLD_FIXED is not offered (a preset cannot keep the full orientation);
  any other value is refused.

- [ ] **Step 2: README.** Add to **Unreleased**: "Minor: one field appended to `GoToPreset`'s goal with a
  default meaning today's behaviour" + one bullet describing it (served by kinova-gen3-ros2, planned by
  RAMMP-CuRobo's `PlanToJoints.hold`). Fix the 1.1.0-era sentence only if it states a current rule.

- [ ] **Step 3: Build.** In a Humble container: `colcon build --packages-select rammp_common_interfaces rammp_arm_interfaces` then `ros2 interface show rammp_arm_interfaces/action/GoToPreset | tail -12`.
  Expected: build succeeds; the three new lines appear last in the goal.

- [ ] **Step 4: Commit** `feat(arm): GoToPreset orientation_hold (HOLD_NONE, HOLD_LEVEL)`.

### Task 2: `PlanToJoints.hold` (RAMMP-CuRobo, IDL only)

**Files:**

- Modify: `rammp_curobo_interfaces/action/PlanToJoints.action` (end of goal)
- Modify: `CHANGELOG.md` (Unreleased)

**Interfaces:**

- Produces: `PlanToJoints.Goal.HOLD_NONE=0, HOLD_LEVEL=1`, `uint8 hold 0` (values match `PlanToPose`'s).

- [ ] **Step 1: Append** a dated `# --- appended 2026-12-04` block mirroring `PlanToPose.action`'s style:
  constants, `uint8 hold 0`, and comments: HOLD_LEVEL = the target's tool position and arm shape, the
  start's tilt, approach heading the target's, wrist free; final joints are not `target_joints`, and
  `goal_mismatch_rad` is then measured to the configuration the planner chose; any other value (2,
  `PlanToPose`'s HOLD_FIXED, included: no fixed hold to a joint goal) fails the goal ("invalid constraint").

- [ ] **Step 2: Build** `colcon build --packages-select rammp_curobo_interfaces` (Humble container).
  Expected: success.

- [ ] **Step 3: Commit** `feat(interfaces): PlanToJoints hold (HOLD_LEVEL to a joint goal's shape)`.

### Task 3: `preferred_exact` on `plan_to_pose` (RAMMP-CuRobo core; the change #83 needs)

**Files:**

- Modify: `core/rammp_curobo/planner.py` — `plan_to_pose(..., preferred=None, preferred_exact=False)`,
  `_ik_toward(self, preferred, exact=False)`
- Modify: `rammp_curobo_interfaces/action/PlanToPose.action` comment on `preferred_joints` (doc only)
- Test: `core/tests/test_smoke.py` (GPU)

**Interfaces:**

- Produces: `CuRoboPlanner.plan_to_pose(position, quaternion, start, quat_order="xyzw", apply_tool_correction=None, constraint=None, via=None, preferred=None, preferred_exact=False) -> PlanResult`.
  `preferred_exact=True` requires `preferred` (else `BAD_PREFERRED`).

- [ ] **Step 1: Failing GPU tests** next to #83's preferred tests, reusing its `_spy_ik`:

  - `test_preferred_exact_seeds_every_ik_seed_from_preferred`: start = retract with joint 1 +0.5 rad;
    goal = `planner.fk(retract)`; `preferred=retract, preferred_exact=True`. Assert the IK call's
    `seed_config.shape == (1, n, 7)` with `n == solve_state.num_ik_seeds` (read it from the spy: the
    second dimension equals the planner's effective IK seed count), every row within 1e-6 of
    `_to_curobo_order(retract)`, and `res.preferred_mismatch_rad < radians(1)`.
  - `test_preferred_exact_without_preferred_is_refused`: `status == "BAD_PREFERRED"`.

- [ ] **Step 2: Run on snorlax** (`-k preferred_exact`). Expected: FAIL (unexpected keyword).

- [ ] **Step 3: Implement.** In `_ik_toward`'s `solve_ik`, when `exact`, seeds =
  `target.repeat(solve_state.num_ik_seeds, 1).view(1, -1, dof)`; otherwise #83's `[target, start]`.
  Docstrings: plain `preferred` is a nudge trajopt can override even for an exact solution (spec,
  Validation); `preferred_exact` is for a configuration known to solve the goal pose. Same caveat in
  `PlanToPose.action`'s `preferred_joints` comment (the action does not get `preferred_exact`).

- [ ] **Step 4: Run** `-k "preferred"` on snorlax. Expected: all #83 preferred tests and the two new ones PASS.

- [ ] **Step 5: Commit** `feat(planner): preferred_exact pins every goal-IK seed to the preferred configuration`.

### Task 4: Held-preset geometry and selection (RAMMP-CuRobo core, pure functions)

**Files:**

- Create: `core/rammp_curobo/held_preset.py`
- Test: `core/tests/test_held_preset.py` (CPU, no cuRobo import)

**Interfaces:**

- Produces:

  - `level_target_quat(start_xyzw, preset_xyzw, min_horizontal=0.3) -> tuple[float, float, float, float]`
    (xyzw): the start orientation turned about world Z per the heading rule. Use
    `geometry.tool_axis` and `geometry.yaw_about_world_z`.
  - `choose_goal_config(candidates, preset, continuous, arm_joints=4, tie_deg=1.0) -> tuple[np.ndarray, float]`:
    the chosen configuration and its joints-1-4 distance from the preset in degrees. `candidates` (N, dof)
    rad; `continuous` bool mask (dof,). Raises `ValueError` on an empty candidate set.
  - `arm_distance_deg(q, ref, continuous, arm_joints=4) -> float`.

- [ ] **Step 1: Failing tests:**

  - `test_tilt_is_kept_exactly`: random start orientations (seeded) against a preset; the angle between the
    start's and the target's tool axes' **vertical components** is \< 1e-9 rad, and the target differs from
    the start only by a rotation about world Z.
  - `test_approach_heading_matches_the_preset`: start approach horizontal at yaw 40 deg, preset at -31 deg
    → target approach at -31 deg (±1e-6).
  - `test_rolled_grasp_still_aligns_the_approach` (the bug the validation found): start = preset rolled 90
    deg about its own tool axis then yawed 50 deg → target approach heading equals the preset's.
  - `test_vertical_approach_falls_back_without_nan` (Review Focus 3): start tool axis straight down →
    finite quaternion, unit norm, tilt kept.
  - `test_choice_is_nearest_on_the_arm_joints` and `test_wrist_flip_tie_goes_to_nearest_overall`: two
    candidates sharing joints 1-4, wrists `[0,0,0]` vs `[pi, -x, pi]` → the one nearer the preset on all joints.
  - `test_winding_is_ignored` (Review Focus 4): preset j1 = +29 deg, candidate j1 = -331 deg → arm distance 0.

- [ ] **Step 2: Run** `python3 -m pytest core/tests/test_held_preset.py -q`. Expected: FAIL (module missing).

- [ ] **Step 3: Implement** the three functions (numpy only).

- [ ] **Step 4: Run.** Expected: PASS.

- [ ] **Step 5: Commit** `feat(planner): held-preset target heading and goal-configuration choice`.

### Task 5: `plan_to_joints(..., hold=HOLD_LEVEL)` (RAMMP-CuRobo core)

**Files:**

- Modify: `core/rammp_curobo/config.py` (`PLANNER_DEFAULTS["planner"]`: the two parameters, with comments)
- Modify: `core/rammp_curobo/planner.py` (`__init__` reads them; `plan_to_joints`; private `_plan_held_preset`)
- Test: `core/tests/test_planner_cpu.py` (refusals, K cap, HOLD_NONE untouched), `core/tests/test_smoke.py` (GPU)

**Interfaces:**

- Consumes: Task 3's `plan_to_pose(..., preferred_exact=True)`; Task 4's three functions.

- Produces: `CuRoboPlanner.plan_to_joints(q_goal, start, method=None, hold=None) -> PlanResult`.
  `hold` in `{None, HOLD_NONE, HOLD_LEVEL}` (from `rammp_curobo.constraints`); any other value (2
  included) → `PlanResult.failure("BAD_CONSTRAINT", ...)`. On HOLD_LEVEL success: `goal_mismatch_rad` = end vs
  the chosen configuration; `preferred_mismatch_rad` reset to None (else the node reports "from
  preferred_joints" for a goal that sent none); `error` stays None (on success it is shown as a warning);
  the arm and wrist distance from the preset (deg) go in a new `PlanResult.note: Optional[str] = None`
  (Python only; the action's Result gains nothing) that the node appends to its message.

- [ ] **Step 1: Failing CPU tests** (`cpu_planner` fixture, IK and `plan_to_pose` monkeypatched):

  - `test_hold_none_takes_todays_path`: `plan_to_joints(q, s, hold=None)` and `hold=0` call the same
    method chain as before (assert `_plan_held_preset` not called).
  - `test_other_holds_are_refused`: `hold=2`, `hold=9` → `BAD_CONSTRAINT`, nothing planned.
  - `test_no_ik_answer_fails_ik_fail` and `test_shape_guard_refuses_past_the_limit` (stub IK returns
    one candidate 25 deg off on joint 2 → `PRESET_SHAPE`, message names 25 and 20).
  - `test_k_is_capped_at_the_ik_seed_count` (Review Focus 5): `num_ik_seeds=None` → `return_seeds == 32`;
    `num_ik_seeds=512` → 128.

- [ ] **Step 2: Failing GPU tests** (example robot, `planner` fixture):

  - `test_held_preset_keeps_the_tilt_and_the_shape`: start = retract with joints 1 and 3 moved 30 and -40
    deg (a level-ish tool); `plan_to_joints(retract, start, hold=HOLD_LEVEL)` succeeds; end's joints 1-4
    within 5 deg of retract; FK tilt along `joint_traj.positions` within the planner's tolerance of the start's.
  - `test_held_preset_from_a_tilted_start_keeps_that_tilt` (Review Focus 2): start tool tilted 20 deg →
    end tilt equals start's within 2 deg (not level).
  - `test_held_preset_twice_in_a_row` (Review Focus 1): second call from the first call's end succeeds
    and moves \< 2 deg on every joint.
  - In the first test also assert `res.preferred_mismatch_rad is None` and `"deg" in res.note`.

- [ ] **Step 3: Run both** (CPU locally, GPU on snorlax `-k held_preset`). Expected: FAIL.

- [ ] **Step 4: Implement `_plan_held_preset(q_goal, start)`:** clamp/validate start as `plan_to_pose` does;
  `fk` of preset and start; `level_target_quat`; IK via `self._motion_gen.ik_solver.solve_single(Pose, retract_config=preset (cuRobo order), seed_config=preset (1,1,dof), return_seeds=K)`; successful
  solutions back to controller order; `choose_goal_config`; guard; then
  `plan_to_pose(preset_pos, target_xyzw, start, apply_tool_correction=False, constraint=PoseConstraint(hold=HOLD_LEVEL), preferred=goal, preferred_exact=True)`; set
  `goal_mismatch_rad`, `note`, total `timing`.

- [ ] **Step 5: Run both.** Expected: PASS. Also the whole `core/tests` (CPU) and `test_smoke.py` (GPU):
  no regressions.

- [ ] **Step 6: Commit** `feat(planner): plan_to_joints HOLD_LEVEL carries a held object to a preset's shape`.

### Task 6: Planner node forwards `PlanToJoints.hold` (RAMMP-CuRobo ROS)

**Files:**

- Modify: `rammp_curobo_ros/rammp_curobo_ros/planner_node.py` (`_plan_to_joints_cb`, result message)
- Test: `rammp_curobo_ros/test/test_joint_hold.py` (stand-in node, as `test_preferred_joints.py` does)

**Interfaces:**

- Consumes: Task 2's goal field; Task 5's `plan_to_joints(..., hold=)` and `PlanResult.note`.

- [ ] **Step 1: Failing tests:** `test_hold_reaches_the_planner` (HOLD_LEVEL → stub planner sees `hold=1`);
  `test_absent_hold_is_none` (default 0 → planner called exactly as today, no `hold` kwarg or `hold=0`);
  `test_fixed_and_unknown_abort_before_planning` (message starts "invalid constraint"); `test_plan_log_records_hold`;
  `test_note_is_appended_to_the_message`.

- [ ] **Step 2: Run** `python3 -m pytest rammp_curobo_ros/test/test_joint_hold.py -q -p no:anyio` (sourced
  Humble with Task 2 built). Expected: FAIL.

- [ ] **Step 3: Implement**, reusing `_HOLD_MODES` and the existing abort pattern.

- [ ] **Step 4: Run** the whole `rammp_curobo_ros/test`. Expected: PASS.

- [ ] **Step 5: Commit** `feat(node): PlanToJoints hold reaches the planner`; add the CHANGELOG
  Unreleased entry for Tasks 3-6 in this commit.

### Task 7: Arm node accepts and forwards `orientation_hold` (kinova-gen3-ros2)

**Files:**

- Modify: `kinova_gen3_ros2/include/kinova_gen3_ros2/goto_preset_server.h` (`validate`, `start_plan`)
- Modify: `kinova_gen3_ros2/include/kinova_gen3_ros2/curobo_plan_client.h`,
  `kinova_gen3_ros2/src/curobo_plan_client.cpp` (`plan_to_joints` gains `uint8_t hold`; new
  `to_planner_joints(uint8_t)` mapping `GoToPreset::Goal` constants to `PlanToJoints::Goal` constants by
  name, throwing on anything else, beside the existing `to_planner`)
- Modify: `kinova_gen3_ros2/test/fake_curobo_server.h` (record `g.hold` for joint plans:
  `std::vector<uint8_t> joint_holds_seen() const`)
- Modify: the other `plan_to_joints` callers pass `PlanToJoints::Goal::HOLD_NONE`:
  `goto_joint_config_server.h:44`, `goto_joint_configs_server.h:77`, and the four calls in
  `test/curobo_plan_client_test.cpp` (plus one new case there: the `hold` reaches the goal sent)
- Test: `kinova_gen3_ros2/test/goto_preset_integration_test.cpp`
- Docs: `docs/guide-goto-actions.md` (a short "Carrying a held object to a preset" section)

**Interfaces:**

- Consumes: Task 1's `GoToPreset` field; Task 2's `PlanToJoints.hold`.

- Produces: `void CuroboPlanClient::plan_to_joints(const std::vector<double>& target_joints, const std::vector<double>& start_joints, uint8_t hold, FeedbackCb on_fb, DoneCb on_done)`.

- [ ] **Step 1: Failing tests** (extend `send_and_get_code` with `uint8_t hold = 0`):
  `HoldLevelIsForwardedToThePlanner` (`fake.joint_holds_seen() == {PlanToJoints::Goal::HOLD_LEVEL}`, result
  kSuccessful); `HoldNoneIsTheDefault` (`{HOLD_NONE}`); `HoldTwoIsRejected` (value 2 → kGoalRejected,
  nothing planned); `UnknownHoldIsRejected` (value 9 → kGoalRejected).

- [ ] **Step 2: Build and run locally** per the kinova-ros2-local-test-build recipe (stab-probe image),
  with Task 1's interfaces worktree and Task 2's `rammp_curobo_interfaces` in the scratch workspace;
  `ctest -R goto_preset` serially, binaries under `timeout -s KILL`. Expected: the four new tests FAIL.

- [ ] **Step 3: Implement.** `validate`: accept `HOLD_NONE`/`HOLD_LEVEL`, else the GoToEEPose-style message
  naming the value and the accepted ones; replace the "no orientation_hold" comment.

- [ ] **Step 4: Run** the full node ctest suite serially. Expected: all PASS.

- [ ] **Step 5: Commit** `feat(presets): GoToPreset orientation_hold HOLD_LEVEL` (code, tests, guide).
  The spec and this plan go in a separate first commit `docs: GoToPreset HOLD_LEVEL design and plan`.

### Task 8: End-to-end offline check on snorlax

**Files:**

- Modify (scratch, not committed): `/tmp/preset-hold-val/validate.py` — replace
  `prototype_preset_level` with `planner.plan_to_joints(preset, start, hold=HOLD_LEVEL)`, `PIN` unused.

- [ ] **Step 1: Run** with the planner worktree's `core/` on `PYTHONPATH` (same `run.sh`).
  Expected, against the spec's table: `home` sideways ≥ 64/69 succeed, every success's joints 1-4 ≤ 3.5 deg
  from home, path tilt ≤ 2.0 deg; cup grasps all `PRESET_SHAPE`; `rest` all refused (`PRESET_SHAPE` or
  `IK_FAIL`); plan time median ≤ 1.0 s, max ≤ 1.5 s.

- [ ] **Step 2: Record** the numbers in the PR descriptions (not in the repos).

## After the plan (user-gated, not tasks)

- Offer Task 3's commit to #83 (push to `feature/81-preferred-joints`), or merge #83 first and rebase.
- Open the three PRs. The node PR's CI builds `rammp_curobo_interfaces` from `kinova_gen3.repos`
  (pinned `v2.0.0`), so it cannot compile until a RAMMP-CuRobo release carries `PlanToJoints.hold` and the
  pin moves; the interfaces change reaches the node image via a rammp-base bump.
- Attended run on gen_1_5: grab the container, `GoToPreset home HOLD_LEVEL`, video + `/ee_state` tilt;
  tune `max_preset_shape_deg` there.
