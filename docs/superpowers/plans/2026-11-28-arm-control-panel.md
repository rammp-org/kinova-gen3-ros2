# Arm Control Panel Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A web page served from the Jetson that exercises the Kinova Gen3 through the arm node (live data, 3D model, jog, modes, gripper, faults, e-stop, control handoff, cuRobo moves), without ever taking the arm out of the driver's control.

**Architecture:** New ament_python package `kinova_gen3_panel` in this repo, one rclpy node `arm_panel`. The node serves static files and one WebSocket from a stdlib asyncio server (no WebSocket library is in the image) on port 8090. The safety logic lives in pure-Python state machines with an injected clock (`jog.py`, `control.py`, `estop.py`). They have no ROS imports, so they are unit-tested on the host. `node.py` wires them to ROS: rclpy timers for the 50 Hz jog stream and the 10 Hz e-stop, and an executor thread separate from the asyncio thread. The page is vanilla ES modules on Alex's style guide, with three.js 0.170 and urdf-loader vendored. A second, small PR in RAMMP-CuRobo adds the latched `/rammp_curobo/collision_model` topic. A third, draft PR in rammp-deployments adds a sheppy alternative.

**Tech Stack:** Python 3.10 (image), rclpy (Humble), asyncio stdlib HTTP + RFC 6455; pytest; three.js 0.170.0, urdf-loader 0.12.x, alex-style-guide `web/` (MIT, commit d1f744f).

**Spec:** `docs/superpowers/specs/2026-11-28-arm-control-panel-design.md`. Read it first; this plan argues from it.

## Global Constraints

- Hard dependency: the arm node only. Imports limited to `rclpy`, `rammp_arm_interfaces`, `rammp_common_interfaces`, `std_msgs`, `std_srvs`, `sensor_msgs`, `diagnostic_msgs`, `rcl_interfaces`, `geometry_msgs`, `ament_index_python`. No cuRobo or orchestrator imports (the panel calls the arm node's `go_to_*`; cuRobo presence is detected by graph name only).
- Everything goes through the arm node. Never call anything that changes the Kinova servoing mode.
- Node name `arm_panel`; owner id and e-stop `source` are both `arm_panel`. The e-stop clearer is `mib` (`rammp::kEStopClearer`, pace-hmi-fw `docs/plans/estop.md` §9).
- Parameters: `host` `0.0.0.0`, `port` `8090`, `jog_deadman_s` `0.18` (see Review question 1), `jog_idle_close_s` `1.0`, `stream_timeout_s` `0.2`, `idle_release_s` `60.0`, `discovery_period_s` `3.0`, `arm_node` `/kinova_gen3_node`.
- Rates: state to page 20 Hz; page "held" 20 Hz; jog stream 50 Hz; e-stop ENGAGED every 100 ms best-effort.
- Jog caps (node clamps, never trusts the page): 0.10 m/s linear, 0.5 rad/s angular, 0.3 rad/s per joint.
- Controllers: joints `joint_velocity` / `joint_velocity_impedance`; EE `ee_twist` / `ee_twist_impedance`. Modes `position`, `soft`, `medium`, `stiff` → `ImpedanceGains.PROFILE_SOFT/MEDIUM/STIFF`.
- Topics/services used: `/joint_states` and `/ee_state` (best-effort), `/gripper_state`, `/control_status` (reliable, transient_local), `/stream_status` (transient_local), `/diagnostics`, `/estop` (best-effort, pub+sub), `/setpoint/joint_velocity`, `/setpoint/twist`, `/setpoint/gripper` (best-effort depth 1), `/arm/robot_description` (reliable, transient_local), `/acquire_control`, `/release_control`, `/open_stream`, `/close_stream`, `/list_controllers`, `/clear_faults`, `/set_contact_thresholds`, `/recover_joint_limits` (feature-detected, `std_srvs/Trigger`), `/kinova_gen3_node/set_parameters` (`global_speed_scale`), `/kinova_gen3_node/get_parameters` (`preset_names`), actions `/go_to_preset`, `/go_to_joint_config`, `/go_to_ee_pose`, and `/rammp_curobo/collision_model` (`std_msgs/String`, reliable, transient_local).
- Python 3.10: no `asyncio.TaskGroup`, `tomllib` or `typing.Self`.
- Vendored web files only; no `http(s)://` URL is fetched at runtime by the page.
- Git: branches `feat/arm-test-panel` (this repo, off this worktree's HEAD, against `dev`), `feat/collision-model` (RAMMP-CuRobo, worktree `~/atdev/RAMMP-CuRobo-collision-model`, off `origin/main`), `feat/arm-panel` (rammp-deployments, worktree `~/atdev/rammp-deployments-arm-panel`, off `origin/dev`). Stage explicit paths, never `git add -A`, never commit `.hil.yml`. Draft PRs only; never merge, tag or release. Run the unslop skill over each PR description.
- No arm motion and no connection to the arm by the agent. On-arm batches are attended and Swapnil confirms each one first. On abra: `docker ps` first, sync to a distinct dir (never `/home/abra/kinova-gen3-driver`), and keep off core 11.
- Commit messages end with the session's attribution lines (Co-Authored-By + Claude-Session).

**Local build/test recipe** (see memories `kinova-ros2-local-test-build`, `node-local-build-curobo-blend`). Make a scratch colcon ws under the scratchpad and `git archive` rammp-interfaces-ros2 `v2.1.0` into `ws/src/`. For the sim tasks, also archive kinova-gen3-driver `origin/dev` and RAMMP-CuRobo's `rammp_curobo_interfaces` at the `kinova_gen3.repos` pin. Mount this worktree read-only at `/ws/src/kinova_gen3_ros2`. Build in `kinova-gen3-ros2:amd64-probe` with `--user $(id -u):$(id -g) -e HOME=/ws`, and run sim in `kinova-gen3-ros2:planframe` (it has xacro). The host-only unit tests: `uv run --with pytest pytest kinova_gen3_panel/test -m "not ros"`.

## Review Focus

1. **Two keys or buttons at once / switching axis mid-hold.** Expected: the latest held axis wins, and releasing any key sends `jog_stop`, so nothing stays stuck on the earlier axis. Pinned by `test_latest_held_axis_wins` and `test_stop_after_axis_switch_zeroes` (Task 2).
1. **A backgrounded or frozen tab** (browsers throttle `setInterval` to ≥1 s). Expected: held messages stop arriving and the deadman zeroes; the page also sends `jog_stop` on `blur` and `visibilitychange`. Pinned node-side by `test_slow_held_stream_stutters_to_zero` (Task 2); page-side checked in Task 8 step 4.
1. **The panel restarted while its old run still holds the arm or the e-stop.** Expected: owner `arm_panel` without our token counts as someone else (ask first). An arm e-stopped with our machine idle can still be released by the self-release path, which only ever sends `NOT_ENGAGED` under `arm_panel`. Pinned by `test_owner_named_like_us_without_token_is_foreign` (Task 3) and `test_release_from_idle_when_arm_estopped` (Task 4).
1. **Hostile or garbage page input** (bad JSON, NaN/inf/1e9 speeds, unknown `t`, binary or oversized frames). Expected: ignored with an `event`, and never a command above the caps. Pinned by `test_clamp_rejects_nonfinite_and_caps` (Task 2), `test_oversized_frame_closes` and `test_binary_frame_ignored` (Task 1), and `test_garbage_messages_do_not_move` (Task 6).
1. **Driver closes the stream underneath us** (contact stop, link `connecting`, e-stop, ownership change) or open is refused while the key stays held. Expected: no reopen loop at 50 Hz; a reopen needs a fresh press (a `jog_stop` first). Pinned by `test_failed_open_needs_fresh_press` and `test_driver_close_needs_fresh_press` (Task 2).

## Review questions for Swapnil (before execution)

1. **Deadman value.** The spec says both "zero when it hasn't heard held for 200 ms" and "stops within 200 ms of pulling the network". With a 50 Hz check, a 0.20 s deadman commands zero up to 0.22 s after the last held. The plan defaults `jog_deadman_s` to **0.18 s**, so zero goes out by 0.20 s, and the tests assert ≤ 0.20 s. With held at 20 Hz, that tolerates three late messages. Keep 0.18, or 0.20 and accept up to 0.22 s?
1. **Owner names.** `/control_status.owner_id` already names the owner, and the orchestrator does not acquire the arm today (rammp-orchestrator dev). So the plan has no orchestrator dependency: the bar shows `owner_id` as is.

______________________________________________________________________

### Task 0: Plan, design note, branch

**Files:**

- Modify: `docs/superpowers/specs/2026-11-28-arm-control-panel-design.md` (append `## Later`: manual gain setting, from Swapnil's 2026-11-28 note)

- Create: `docs/superpowers/plans/2026-11-28-arm-control-panel.md`

- [ ] **Step 1:** On branch `feat/arm-test-panel` (from this worktree's HEAD `26be786`), commit both files: `docs: arm control panel plan; manual gains noted as Later`.

### Task 1: Package scaffold and the stdlib HTTP/WebSocket server

**Files:**

- Create: `kinova_gen3_panel/package.xml`, `setup.py`, `setup.cfg`, `resource/kinova_gen3_panel`, `kinova_gen3_panel/__init__.py`, `kinova_gen3_panel/wsserver.py`, `kinova_gen3_panel/pytest.ini` (marker `ros`), `test/test_wsserver.py`, `test/ws_client.py`
- Modify: `Dockerfile` (COPY `kinova_gen3_panel/package.xml` for rosdep; add `kinova_gen3_panel` to `--packages-up-to`), `.github/workflows/build.yml` (add `kinova_gen3_panel` to `colcon test --packages-select`), `.pre-commit-config.yaml` (top-level `exclude: '^kinova_gen3_panel/web/vendor/'`)

**Interfaces:**

- Produces (`wsserver.py`, no ROS imports):

  - `class WsClient`: `id: str`, `peer: str`, `async send_text(s: str) -> None` (drops the client if its transport write buffer exceeds 1 MiB), `async close() -> None`.
  - `class PanelServer(static_root: Path, resolve_mesh: Callable[[str], Path | None], on_connect, on_message, on_disconnect, max_frame=65536, ping_s=2.0, dead_s=6.0)`: `async start(host, port) -> int` (returns the bound port, so tests use port 0), `async stop()`. Callbacks: `on_connect(c: WsClient)`, `on_message(c, text: str)`, `on_disconnect(c, reason: str)`, where reason is `"closed" | "timeout" | "error"`.
  - Routes: `GET /` → `index.html`; `GET /<path>` → files under `static_root` only; `GET /pkg/<name>/<rel>` → `resolve_mesh("/pkg/<name>/<rel>")`; `GET /ws` with Upgrade → WebSocket. 404 otherwise; `HEAD` supported; `Connection: close` on static responses; `.js` served as `text/javascript`, `.stl` `model/stl`, `.dae` `model/vnd.collada+xml`.
  - Frame codec helpers, also used by the test client: `encode_frame(payload: bytes, opcode: int, mask: bool) -> bytes`, `async read_frame(reader, max_len) -> (fin, opcode, payload)`.

- `test/ws_client.py`: `async connect(port) -> Client` with `send_json(obj)`, `recv_json(timeout)`, `close()` (close frame + FIN), `drop()` (TCP abort, no close frame), and `go_silent()` (keep the socket open, send nothing, ignore pings: a pulled network).

- [ ] **Step 1: Write failing tests** in `test/test_wsserver.py` (pytest-asyncio is not in the image; use `asyncio.run` inside plain tests):

  - `test_handshake_accept_key`: the RFC 6455 example key `dGhlIHNhbXBsZSBub25jZQ==` → `s3pPLMBiTxaQ9kYGzzhZRbK+xOo=`.
  - `test_text_roundtrip_and_disconnect_reasons`: echo via `on_message`; `close()` → reason `"closed"`; `drop()` → `"closed"` or `"error"` within 0.5 s.
  - `test_silent_client_times_out`: with `ping_s=0.1, dead_s=0.3`, `go_silent()` → `on_disconnect(reason="timeout")` within 0.5 s.
  - `test_fragmented_text_reassembled`; `test_binary_frame_ignored` (no `on_message`, connection stays up); `test_oversized_frame_closes` (`max_frame+1` → close code 1009); `test_unmasked_client_frame_closes` (1002).
  - `test_static_and_traversal`: `/` serves index; `/../setup.py`, `/%2e%2e/x` and `/pkg/x/../../etc/passwd` → 404; `.js` content type.

- [ ] **Step 2:** Run `uv run --with pytest pytest kinova_gen3_panel/test/test_wsserver.py -v`. Expected: fail (module missing).

- [ ] **Step 3: Implement** `wsserver.py` on `asyncio.start_server`. Resolve static paths with `Path.resolve()` and check `is_relative_to(static_root.resolve())`. One reader task per client, plus a ping task that tracks the last-received time.

- [ ] **Step 4:** Re-run. Expected: all pass. `ruff check`/`ruff format` clean.

- [ ] **Step 5:** Commit: package scaffold, server, tests, Dockerfile/CI/pre-commit edits.

### Task 2: Jog stream, caps, tool frame, modes

**Files:**

- Create: `kinova_gen3_panel/jog.py`, `kinova_gen3_panel/modes.py`, `test/test_jog.py`, `test/test_modes.py`

**Interfaces:**

- `modes.py`, the one place a mode becomes a controller and gains. The Later custom-gains item adds a `custom` argument here and nowhere else:

  - `MODES = ("position", "soft", "medium", "stiff")`
  - `controller_for(target: str, mode: str) -> str` (`target` is `"joint"` or `"ee"`)
  - `gains_for(mode: str) -> tuple[int, int]` returning `(control_mode, gains_profile)`: position → `(0, 0)`, soft/medium/stiff → `(1, 1|2|3)` (`CONTROL_MODE_*`, `ImpedanceGains.PROFILE_*` values as ints; the node fills the messages).

- `jog.py`:

  - `CAPS = {"lin": 0.10, "ang": 0.5, "joint": 0.3}`
  - `jog_command(target, axis, direction, frac, frame, ee_quat_xyzw) -> tuple[float, ...] | None`: 7 joint rates for `target="joint"` (axis 0..6), or 6 twist values `[vx,vy,vz,wx,wy,wz]` in arm_mount for `target="ee"` (axis one of `x y z roll pitch yaw`; `frame="tool"` rotates by the quaternion). `frac` is clamped to \[0, 1\]. Returns `None` for non-finite input, an unknown axis, `direction ∉ {-1, 1}`, or `frame="tool"` with no pose yet.
  - `rotate(q_xyzw, v3) -> v3`.
  - `@dataclass Step: kind: Literal["open","send","close","idle"]; controller: str = ""; values: tuple = ()`
  - `class JogStream(deadman_s, idle_close_s)`: `held(controller: str, values: tuple, now: float)`, `stop(now)`, `tick(now) -> Step`, `opened(ok: bool)`, `closed()` (stream gone, either from our own close or `/stream_status.open == False`), and the properties `active`, `controller`.
  - Rules: CLOSED + fresh held → `open`. OPENING → `idle`. OPEN, same controller, last held within `deadman_s` → `send(values)`. Past the deadman → `send(zeros)`. Past `deadman_s + idle_close_s` → `close`. Held for a different controller while OPEN → `close`, then `open` the new one. `stop()` makes the next tick send zeros. `opened(False)` or a `closed()` that we did not ask for drops the command and latches until the next `stop()` (fresh-press rule).

- [ ] **Step 1: Write failing tests** (fake clock `t`; `D = 0.18`):

  - `test_open_then_send`: held at t=0 → `open`; `opened(True)`; tick at 0.02 → `send(values)`.
  - `test_deadman_zeroes_within_200ms`: last held at t=0.0, ticks every 0.02. The first zero send is at t ≤ 0.20 and no non-zero send comes after t=0.18.
  - `test_stop_zeroes_on_next_tick` (key release, tab close): `stop(0.05)`, then tick(0.05) → zeros.
  - `test_idle_close_after_zeros`: zeros until `D + 1.0`, then `close`.
  - `test_controller_switch_closes_then_reopens`.
  - `test_latest_held_axis_wins`; `test_stop_after_axis_switch_zeroes`.
  - `test_held_during_opening_expires`: held only at t=0, `opened(True)` at t=0.30 → first send is zeros.
  - `test_failed_open_needs_fresh_press`: `opened(False)`, held keeps coming → only `idle`; after `stop()` + held → `open`.
  - `test_driver_close_needs_fresh_press`: OPEN, then `closed()` unasked, held keeps coming → no `open` until `stop()`.
  - `test_slow_held_stream_stutters_to_zero`: held every 1.0 s (background tab) → zeros between helds; no non-zero send more than `D` after a held.
  - `test_clamp_rejects_nonfinite_and_caps`: frac=5 → |v| = cap; NaN/inf/frac=-1 → None or 0; joint axis 7 → None.
  - `test_tool_frame_rotation`: quaternion for 90° about z; tool +x → mount +y (linear and angular).
  - `test_modes`: `controller_for("ee","stiff") == "ee_twist_impedance"`, `controller_for("joint","position") == "joint_velocity"`, `gains_for("medium") == (1, 2)`, unknown mode → `ValueError`.

- [ ] **Step 2:** Run. Expected: fail.

- [ ] **Step 3:** Implement `modes.py` and `jog.py`.

- [ ] **Step 4:** Run. Expected: pass.

- [ ] **Step 5:** Commit.

### Task 3: Control handoff state machine

**Files:**

- Create: `kinova_gen3_panel/control.py`, `test/test_control.py`

**Interfaces:**

- `@dataclass Status: owned: bool; owner_id: str; generation: int; estopped: bool; arbitration_enabled: bool`

- `class Decision(Enum): PROCEED, ACQUIRE, CONFIRM, VIEW_ONLY`

- `class Control(owner_id="arm_panel", idle_release_s=60.0)`:

  - `on_status(s: Status) -> str | None`: returns who took it (owner_id, or `"e-stop"` when `estopped`, or `"nobody"`) when we just lost it. We lose it iff `holding` and (`s.generation > self.generation`, or `s.generation == self.generation` and not `s.owned`). A status with a generation below ours is stale and ignored.
  - `request(client_id: str, force: bool, now: float) -> tuple[Decision, str]`: the string is the confirm text. Another browser controls and no `force` → `CONFIRM` ("Another browser has control. Take over?"). With `force` the controller switches to `client_id`. If we hold the arm → `PROCEED`. If `status.owned` (any owner, including `arm_panel` without our token) and no `force` → `CONFIRM` with `f"{owner} has the arm. Take it? Its arm motion stops."`. Otherwise → `ACQUIRE`. Every non-CONFIRM result records `client_id` as the controller and `now` as the last command.
  - `acquired(token: bytes, generation: int)`, `released()`, `touch(now)` (a command arrived), `should_idle_release(now, busy: bool) -> bool`, `client_gone(client_id) -> bool` (True: the panel must stop motion and release), and the properties `holding`, `token`, `controller_client`.

- [ ] **Step 1: Write failing tests:** `test_first_command_acquires`; `test_foreign_owner_needs_confirm_then_acquires`; `test_owner_named_like_us_without_token_is_foreign`; `test_generation_bump_is_loss_and_no_reacquire` (after loss, `request` without force → `CONFIRM`); `test_estop_clearing_ownership_is_loss` (same generation, owned False, estopped → `"e-stop"`); `test_stale_status_ignored`; `test_idle_release_after_60s_not_while_busy`; `test_controller_disconnect_releases`; `test_viewer_disconnect_does_not_release`; `test_second_browser_needs_takeover_confirm`.

- [ ] **Step 2:** Run. Expected: fail.

- [ ] **Step 3:** Implement.

- [ ] **Step 4:** Run. Expected: pass.

- [ ] **Step 5:** Commit.

### Task 4: E-stop state machine

**Files:**

- Create: `kinova_gen3_panel/estop.py`, `test/test_estop.py`

**Interfaces:**

- `@dataclass Out: state: int; pub_seq: int; reason: str` (the node fills `source="arm_panel"`, `clear_target=""`, `clear_pub_seq=0`, and the stamp)

- `@dataclass Seen: state: int; source: str; pub_seq: int; clear_target: str; clear_pub_seq: int`

- `class EStop(source="arm_panel", clearer="mib", clearer_window_s=1.0, tail_s=1.0)`:

  - `press(now) -> list[Out]`: send ENGAGED at once. `engaged_pub_seq` is that message's seq. State → `engaged` (also from `releasing`/`tail`).
  - `request_release(now, arm_estopped: bool) -> list[Out]`: from `engaged`, go to `releasing`. Then, if no message from `clearer` arrived within `clearer_window_s`, self-release: send NOT_ENGAGED now and go to `tail`. From `idle` with `arm_estopped` (a previous panel run's stop): send NOT_ENGAGED and go to `tail`.
  - `on_message(m: Seen, now) -> list[Out]`: our own source is ignored. Any message from the clearer refreshes `clearer_last`. A clear attempt is accepted iff `source == clearer`, `state == NOT_ENGAGED`, `clear_target == self.source`, the machine is `releasing`, and `serial_ge(clear_pub_seq, engaged_pub_seq)`. Accepting sends NOT_ENGAGED at once and goes to `tail`.
  - `tick(now) -> list[Out]` (10 Hz): `engaged`/`releasing` → ENGAGED. `releasing` with the clearer silent for over `clearer_window_s` → self-release. `tail` → NOT_ENGAGED until `tail_s` has passed, then `idle`. `idle` → nothing (never a watched source).
  - `serial_ge(a, b) -> bool` (uint32 serial arithmetic); `pub_seq` is +1 per message and wraps at 2³².
  - The `state` property is `"idle" | "engaged" | "releasing" | "tail"`, and `clearer_present(now) -> bool`.

- [ ] **Step 1: Write failing tests:** `test_press_sends_now_and_every_tick`; `test_idle_is_silent`; `test_self_release_without_clearer` (dojo); `test_waits_for_clear_attempt_with_clearer` (mib heard 0.5 s ago → stays ENGAGED until an attempt arrives); `test_accepts_clear_attempt` (answer seq > clear_pub_seq); `test_refuses_stale_clear_pub_seq`; `test_refuses_attempt_for_other_target_or_from_non_clearer`; `test_refuses_attempt_before_release_requested`; `test_repress_during_releasing_resets_engaged_seq`; `test_clearer_goes_silent_while_releasing_self_releases`; `test_tail_then_silent`; `test_pub_seq_wraps`; `test_release_from_idle_when_arm_estopped`; `test_ignores_own_echo`.

- [ ] **Step 2:** Run. Expected: fail.

- [ ] **Step 3:** Implement.

- [ ] **Step 4:** Run. Expected: pass.

- [ ] **Step 5:** Commit.

### Task 5: Feature discovery and mesh URLs

**Files:**

- Create: `kinova_gen3_panel/features.py`, `kinova_gen3_panel/meshes.py`, `test/test_features.py`, `test/test_meshes.py`

**Interfaces:**

- `features.py`: `@dataclass Graph: services: set[str]; topics_with_publishers: set[str]`. `discover(g: Graph) -> dict[str, dict]` maps each of `arm`, `recover_joint_limits`, `planned_moves`, `collision_model` to `{"ok": bool, "why": str}`:

  - `arm`: `/open_stream` and `/clear_faults` services. Missing → "The arm node isn't running."
  - `recover_joint_limits`: `/recover_joint_limits`. Missing → "Joint-limit recovery isn't available on this arm node."
  - `planned_moves`: `/go_to_preset/_action/send_goal` and `/rammp_curobo/plan_to_joints/_action/send_goal`. Missing → "cuRobo isn't running."
  - `collision_model`: a publisher on `/rammp_curobo/collision_model`. Missing → "cuRobo isn't publishing its collision model."

- `meshes.py`: `rewrite_urls(urdf: str, share_of: Callable[[str], str | None]) -> str` turns `package://NAME/rel` into `/pkg/NAME/rel`, and a `file:///abs` that lies under a known package share into its `/pkg/` form (other `file://` paths are left alone and won't load). `resolve(url_path: str, share_of) -> Path | None` maps `/pkg/NAME/rel` to a real file inside that share; traversal and symlinks out of it → None. `share_of` wraps `ament_index_python.get_package_share_directory` (None on `PackageNotFoundError`); `known_shares()` lists the packages named in the URDF.

- [ ] **Step 1: Write failing tests:** each feature on/off with its exact `why`; `package://kortex_description/arms/gen3/7dof/meshes/base_link.STL` → `/pkg/kortex_description/arms/gen3/7dof/meshes/base_link.STL`; file-URL rewrite; traversal → None; unknown package → None.

- [ ] **Step 2:** Run. Expected: fail.

- [ ] **Step 3:** Implement.

- [ ] **Step 4:** Run. Expected: pass.

- [ ] **Step 5:** Commit.

### Task 6: The node: ROS wiring, protocol, launch, fake-arm integration tests

**Files:**

- Create: `kinova_gen3_panel/node.py` (Node subclass `ArmPanel` + `main()`), `kinova_gen3_panel/protocol.py`, `launch/panel.launch.py`, `test/fake_arm.py`, `test/test_protocol.py`, `test/test_node_fake_arm.py` (marked `ros`)
- Modify: `setup.py` (console script `arm_panel = kinova_gen3_panel.node:main`; data_files for `launch/` and the whole `web/` tree)

**Interfaces:**

- Consumes: Tasks 1–5 as declared.

- `protocol.py` (pure): `parse(text: str) -> dict | None` validates `t` and field types per message. Unknown or invalid input → None (the node answers `event` "ignored: <why>").

- Page → node messages (`t` field):

  - `jog {target, axis, dir, frame}` (held, 20 Hz) and `jog_stop {}`
  - `jog_speed {frac}` and `mode {mode}`
  - `estop {}` and `estop_release {}`
  - `take_control {force}`, `release {}` and `takeover {}`
  - `speed_scale {value, force}`: lowering needs no control; raising goes through `Control.request`
  - `contact_profile {profile: "sensitive"|"default"|"loose", force}` and `gripper {position, force}`
  - `clear_faults {}` and `recover_joint_limits {}`
  - `goal {kind: "preset"|"joints"|"pose", name?, joints?[7], pose?{xyz[3], quat_xyzw[4]}, hold?, speed, force}` and `cancel_goal {}`
  - Any message that commands the arm accepts `force` and may be answered with `confirm {req, text}`. The page re-sends `req` with `force: true`.

- Node → page messages:

  - `hello {client, role, features, caps, modes, presets, urdf}` (urdf already rewritten)
  - `state` at 20 Hz: `{q[7], qd[7], tau[7], ee{pose[7], twist[6], wrench[6]}, gripper{position, effort, present}, control{owned, owner, generation, ours, estopped, arbitration}, role, estop{state, clearer}, jog{active, controller, mode, frac}, speed_scale, contact{profile, level, message}, link{level, message}, goal{kind, phase, fraction, status, text}|null}`
  - `diag [{name, level, message}]` at 1 Hz, `features {...}` on change, `collision_model <parsed JSON>` on change, `confirm {...}`, and `event {level: "info"|"warn"|"error", text}`.

- Threading: rclpy `MultiThreadedExecutor` in a daemon thread and asyncio in the main thread. One `threading.Lock` guards the state machines. The jog tick is an rclpy 50 Hz timer and the e-stop tick a 10 Hz timer, each in its own MutuallyExclusive group. Service and action calls use `call_async`; results go back to the page through `loop.call_soon_threadsafe`. `jog_stop`, client disconnect and control loss call `JogStream.stop()` and run one tick at once, without waiting for the timer.

- Order on release: stop jog → zeros → `close_stream` → `release_control`. Releasing never sends motion.

- Goals: one at a time, `sender_id="arm_panel"`, token, `control_mode`/`gains` from `modes.gains_for`. Cancelled when the controlling browser disconnects or on `cancel_goal`. Jog is refused while a goal runs, and a goal is refused while a jog stream is open.

- Speed scale: read from the `Speed scale` diagnostics key `global_speed_scale` (status name ends with `Speed scale`); set via `SetParameters` on `<arm_node>/set_parameters`. Contact profile: from the `Contact detection` key `profile`. Link: the `Arm link` level and message.

- Presets: `preset_names` from `<arm_node>/get_parameters` when `planned_moves` turns on, always including `home` and `rest`.

- `test/fake_arm.py`: a `FakeArm(Node)` serving `/acquire_control` (mints a token, bumps generation, publishes `/control_status`), `/release_control`, `/open_stream` (configurable accept/refuse), `/close_stream`, `/clear_faults`, `/list_controllers`, and a `/stream_status` publisher. It records every `/setpoint/*` and `/estop` message with `time.monotonic()`. `seize(owner)` simulates another owner taking the arm.

- [ ] **Step 1: Write failing tests.**

  - `test_protocol.py`: valid messages parse; NaN, strings in number fields, an unknown `t` and missing fields → None.
  - `test_node_fake_arm.py` runs the node in-process on port 0 with a random `ROS_DOMAIN_ID` and `idle_release_s=1.0`. Each stop test streams `jog` at 20 Hz for 1 s, then:
    - `test_key_release_stops`: `jog_stop` → first all-zero setpoint ≤ 0.20 s after it, and no non-zero setpoint after it.
    - `test_tab_close_stops`: `close()` → same bound.
    - `test_network_loss_stops`: `go_silent()` → zero ≤ 0.20 s after the last held received.
    - `test_takes_control_on_first_command_only`: connecting acquires nothing; the first `jog` acquires once.
    - `test_foreign_owner_confirm`: `seize("fridge_peering")` first → `confirm` text names `fridge_peering`, and nothing streams until `force`.
    - `test_loss_stops_and_reports`: while jogging, `seize("x")` → zeros, then `event` "x took the arm", and no re-acquire.
    - `test_release_on_disconnect_and_idle`: `release_control` is called after disconnect, and after 1 s idle.
    - `test_viewer_is_view_only`: a second client's `jog` → `confirm` takeover; with force it controls, and the first client's jog stops.
    - `test_estop_engaged_every_100ms`: `estop` → ENGAGED from `arm_panel` at 10 ± 2 Hz; `estop_release` with no `mib` → NOT_ENGAGED, then silence after ~1 s.
    - `test_estop_works_without_control`: e-stop from a viewer client.
    - `test_garbage_messages_do_not_move`: bad JSON, `{"t":"jog","dir":1e9}`, NaN → no setpoint above the caps, and `event`s are sent.
    - `test_speed_scale_lower_free_raise_needs_control`: lowering calls `set_parameters` without acquiring; raising goes through acquire (with a fake `SetParameters` service on the fake arm).
    - `test_gripper_needs_control`: `gripper` acquires first, then `/setpoint/gripper` carries our token.
    - `test_features_light_up`: a `/recover_joint_limits` Trigger service created mid-test → `features` event within `discovery_period_s + 1`.

- [ ] **Step 2:** Run in the amd64-probe container (recipe above): `colcon build --packages-select rammp_common_interfaces rammp_arm_interfaces kinova_gen3_panel && colcon test --packages-select kinova_gen3_panel && colcon test-result --verbose`. Expected: fail.

- [ ] **Step 3:** Implement `protocol.py`, `node.py` and `panel.launch.py` (args `port`, `host`; node `arm_panel`, `output=screen`).

- [ ] **Step 4:** Run. Expected: all pass, three runs in a row (timing tests must not flake).

- [ ] **Step 5:** Commit.

### Task 7: Vendored web assets

**Files:**

- Create: `kinova_gen3_panel/scripts/vendor_web.sh`, `kinova_gen3_panel/web/vendor/{ax,fonts,three,urdf-loader}/…` (each with its LICENSE), `kinova_gen3_panel/web/vendor/README.md` (source, version, commit and license of each), `test/test_web_offline.py`

**Interfaces:**

- The script fetches pinned versions into a fresh empty temp dir and copies only what's needed:

  - three@0.170.0: `build/three.module.js` plus whatever it imports (`three.core.js` if 0.170 splits), and `examples/jsm/{controls/OrbitControls.js, renderers/CSS2DRenderer.js, loaders/STLLoader.js, loaders/ColladaLoader.js, loaders/TGALoader.js}` and their transitive relative imports
  - urdf-loader `src/URDFLoader.js` and `src/URDFClasses.js` (pin the newest 0.12.x that imports `three/examples/jsm/...`)
  - alex-style-guide `web/{tokens.css, ax-fx.js, ax-charts.js, ax-three.js}` and `fonts/*.ttf` + `OFL.txt` at commit `d1f744f`

- `vendor/fonts/fonts.css` declares `@font-face` for Roboto 400/500/700, Roboto Condensed 500/700 and Roboto Mono 400/500, all pointing at the local TTFs. This replaces the Google Fonts link.

- The page's import map: `"three": "./vendor/three/build/three.module.js"`, `"three/addons/": "./vendor/three/examples/jsm/"`, `"three/examples/jsm/": "./vendor/three/examples/jsm/"`.

- [ ] **Step 1: Write failing test** `test_web_offline.py`. Walk `web/index.html` (its import map, `<script src>` and `<link href>`) and every `.js` under `web/` for `import … from '…'`, `import('…')` and `url(…)` in CSS. Every relative target must resolve, through the import map, to an existing file under `web/`. No `http://` or `https://` may appear outside comments, LICENSE and README files.

- [ ] **Step 2:** Run. Expected: fail (no web/).

- [ ] **Step 3:** Run the script, add a stub `web/index.html` that imports `ax-three.js` and URDFLoader, and record versions in the README.

- [ ] **Step 4:** Run. Expected: pass.

- [ ] **Step 5:** Commit (vendor files as their own commit, so the review diff stays readable).

### Task 8: The page

**Files:**

- Create/replace: `kinova_gen3_panel/web/index.html`, `web/app.js` (socket, state, controls, keys, charts, tables), `web/view3d.js` (URDF in `axScene`, joint updates, collision geometry toggle, cuRobo spheres and world boxes)

**Interfaces:**

- Consumes the Task 6 protocol exactly.

- Layout, per SKILL.md: header with `■ Arm control panel`, then meta (link state, `arbitration off` when disabled, `.ax-status live`), then the control bar on the right (owner, Take control / Release / Take over) and a large E-STOP button that is always visible (sticky). Below it, tiles (joint q/qd/tau, EE pose, wrench, gripper, speed scale, owner) and a grid: 3D view | jog panel (EE ±x/y/z/roll/pitch/yaw, mount/tool toggle, joint ± ×7, speed slider, mode select). Then charts: joint torque j1–j4, joint torque j5–j7 (the 6-series rule), and EE force; 10 s window, every axis titled (`Joint torque, N·m`, `Force, N`, `Time before now, s`). Then the gripper, faults and settings panel (Clear faults, Recover joint limits, contact profile, speed scale), planned moves (presets, joint target with "Use current", EE target with offsets from current, hold, move speed default 0.3, progress, Cancel), and the diagnostics table.

- Keys: W/S x, A/D y, R/F z, J/L roll, I/K pitch, U/O yaw; Escape = e-stop. Key auto-repeat is ignored (held is timer-driven).

- Hold logic: on pointerdown or keydown start a 50 ms `setInterval` sending `jog`. On pointerup, pointercancel, pointerleave, keyup, window `blur` or `visibilitychange` (hidden), and on socket close, clear it and send `jog_stop`.

- A missing feature renders as one muted line with its `why`, never as a dead button. A view-only page disables commanding controls and shows Take over. A `confirm` opens a dialog with the node's text.

- 3D: `URDFLoader` with `packages: n => '/pkg/' + n` (the node already rewrote the URLs, so this is the fallback). The root is rotated from ROS Z-up to three's Y-up and scaled to the scene's units. Joint values come from `state.q` and the gripper knuckle from `gripper.position` (the 0..1 range mapped onto the knuckle joint limits). The collision toggle shows the URDF's `<collision>` geometry. Spheres attach to the matching link objects; boxes sit under the root, since the root link is `arm_mount`.

- [ ] **Step 1:** Run `test_web_offline.py`. Expected: pass with the real page.

- [ ] **Step 2:** Run against the fake arm, with a small `test/fake_state_pub.py` publishing `/joint_states`, `/ee_state`, `/arm/robot_description` (the level-mount render from Task 9's sim) and `/diagnostics`. Open the page in a browser via the `run` skill and screenshot: tiles move, 3D arm animates, charts draw, missing features show their muted lines.

- [ ] **Step 3:** Fix what the screenshots show is wrong.

- [ ] **Step 4:** Manual stop checks in the browser with a console timer: hold W, then (a) release, (b) switch tabs, (c) close the tab. Each must produce `jog_stop` or silence, and the fake arm must log zeros within 0.20 s.

- [ ] **Step 5:** Commit.

### Task 9: Sim end-to-end and stop latency on a real driver loop

**Files:**

- Create: `kinova_gen3_panel/test/e2e_sim.py` (manual, not in colcon test: a WS client against a running panel + sim arm)

**Interfaces:**

- `e2e_sim.py --port 8090 --report out.json`. It runs each Done-when item it can drive: live data arrives, every jog (EE mount and tool, joints, position and each impedance mode), clear faults, e-stop and release (dojo path), hand back.

  - It measures, per jog case × {key release, tab close, network loss}: `t_zero` (from the trigger to the first zero setpoint seen on `/setpoint/*`) and `t_still` (from the trigger to `max|qd| < 0.01 rad/s` on `/joint_states`). It runs 10 trials each and reports p50/max.
  - It exits non-zero if any `t_zero` > 0.20 s.

- [ ] **Step 1:** Build arm node + description + panel in the scratch ws (recipe above). Start `bringup.launch.py sim:=true mount_file:=…/level.yaml arbitration_mode:=disabled` in planframe, then `ros2 launch kinova_gen3_panel panel.launch.py`.

- [ ] **Step 2:** Run `e2e_sim.py`. Expected: all items pass and every `t_zero` ≤ 0.20 s. Record `t_still` (driver deceleration) honestly. Run again with `arbitration_mode:=enforced`.

- [ ] **Step 3:** Load the page in a browser against the sim, check the 3D model with real meshes, and screenshot.

- [ ] **Step 4:** Fix what fails (systematic-debugging), re-run, and commit the script and fixes.

### Task 10: Docs

**Files:**

- Create: `docs/panel.md`

- Modify: `docs/_meta.js` (add `panel: 'Arm control panel'` after `'guide-goto-ee-pose'`), `CHANGELOG.md` (an `## Unreleased` entry)

- [ ] **Step 1:** Write `docs/panel.md`: what it is; starting it (`ros2 launch kinova_gen3_panel panel.launch.py`, sheppy alternative); the open-port warning (no auth, binds all interfaces including Tailscale; `host` parameter); features and what lights them; control handoff rules; jog keys and stopping guarantees with the measured numbers; e-stop rules (dojo vs chair, chair checks pending); the protocol summary; and the Later item.

- [ ] **Step 2:** `pre-commit run --files docs/panel.md docs/_meta.js CHANGELOG.md`. Expected: pass (mdformat).

- [ ] **Step 3:** Commit.

### Task 11: cuRobo collision model (RAMMP-CuRobo PR)

**Files** (in worktree `~/atdev/RAMMP-CuRobo-collision-model`, branch `feat/collision-model` off `origin/main`):

- Create: `core/rammp_curobo/collision_model.py`, `core/tests/test_collision_model.py`
- Modify: `core/rammp_curobo/planner.py` (`CuRoboPlanner.collision_model()`), `rammp_curobo_ros/rammp_curobo_ros/planner_node.py` (latched publisher), `rammp_curobo_ros/test/test_node_wiring.py` (or a new `test_collision_model_topic.py`), `README.md`/`INTEGRATION.md` (the topic), `CHANGELOG.md`

**Interfaces:**

- `collision_model(collision_spheres: dict, sphere_buffer: float, base_frame: str, world_boxes: list[dict], world_name: str) -> dict`, with no torch or curobo imports:

  ```json
  {"version": 1, "frame": "arm_mount", "world_name": "...", "sphere_buffer": 0.005,
   "spheres": [{"link": "arm_shoulder_link", "center": [x, y, z], "radius": r}],
   "world": [{"name": "table", "layer": "scene", "type": "cuboid",
              "dims": [dx, dy, dz], "pose": [x, y, z, qw, qx, qy, qz]}]}
  ```

  Spheres with radius ≤ 0 are dropped. Inputs come from `self._robot_cfg["kinematics"]["collision_spheres"]`, `["collision_sphere_buffer"]`, `self.base_frame` and `self.world_boxes`.

- The node publishes `~/collision_model` (`/rammp_curobo/collision_model`), `std_msgs/String`, QoS reliable + transient_local depth 1. It publishes at ready, after a successful `set_world` and after `reset`. A publish failure logs and never fails the service.

- [ ] **Step 1: Failing tests:** `test_collision_model.py` (shape, dropped zero-radius spheres, pose order preserved, JSON-serialisable). In the node test, `_FakePlanner.collision_model()` returns a dict; a late-joining subscriber still receives it (latched), and it is republished after `set_world`.

- [ ] **Step 2:** Run per the repo's CLAUDE.md test commands (core: `pytest core/tests/test_collision_model.py`; node tests in its image or with ROS sourced). Expected: fail.

- [ ] **Step 3:** Implement.

- [ ] **Step 4:** Run. Expected: pass; pre-commit clean.

- [ ] **Step 5:** Commit, push, open a draft PR against `main` (description through unslop).

### Task 12: Panel against cuRobo (overlay and planned moves)

**Files:**

- Modify only as fixes require (`node.py`, `view3d.js`, `app.js`).

- [ ] **Step 1:** Add `test_collision_model_forwarded` to `test_node_fake_arm.py`: a fake latched publisher on `/rammp_curobo/collision_model` → the client receives `collision_model` within `discovery_period_s + 1`, and malformed JSON → an `event`, not a crash. Run. Expected: pass.

- [ ] **Step 2:** If an amd64 cuRobo is runnable locally, run the stack with the Task 11 branch; otherwise this check moves to the Jetson in Task 13. Check presets, joint and EE goals with progress and Cancel, the overlay, and the cancel on browser disconnect.

- [ ] **Step 3:** Commit fixes.

### Task 13: Jetson measurements and the attended checklist

**Files:**

- Create: `kinova_gen3_panel/scripts/rt_csv_stats.py` (reads `--rt-csv` output with columns `cycle_index,wake_jitter_ns,comm_ns,compute_ns,cycle_ns,flags`; prints p50/p99/p99.9/max of `cycle_ns` and `wake_jitter_ns`, plus the overrun count, `flags & 1`), `kinova_gen3_panel/scripts/measure_cpu.sh` (runs `pidstat -p <pid> 1` or samples `/proc/<pid>/stat` for N s; prints mean/max % of one core)

- [ ] **Step 1:** Unit-test `rt_csv_stats.py` on a synthetic CSV (known percentiles, two overruns). Commit.

- [ ] **Step 2:** On abra via hardware-loop: `docker ps` first, sync to a distinct dir, and build the image there (arm64). Run the sim arm node with `--rt-csv`, `ROS_DOMAIN_ID` ≠ 0 and `--cpu -1`, which keeps it off core 11. Measure 60 s each of: no panel; panel with no page; page open; page open and jogging (scripted `e2e_sim.py` loop). Record panel CPU and sim cycle stats. These are sim numbers and get labelled as such.

- [ ] **Step 3:** Write the attended on-arm checklist for Swapnil: each motion batch with what it does, speed and mode. It covers the `--rt-csv` timing on the real driver with and without the panel (open, then jogging); jog EE/joints in position and impedance; the three stop cases measured on the real arm; clear faults; e-stop and release on dojo; the hand-back with an orchestrator-held arm; and the chair e-stop checks from the spec. It goes in the PR body. Nothing runs until he confirms each batch.

### Task 14: Sheppy alternative (rammp-deployments draft PR)

**Files** (worktree `~/atdev/rammp-deployments-arm-panel`, branch `feat/arm-panel` off `origin/dev`):

- Modify: `december_2026/sheppy-manifest.yaml` (new node `arm_panel`, alternative `kinova_gen3_panel_nightly`: image `ghcr.io/rammp-org/kinova-gen3-ros2:nightly`, host network/ipc, the same cyclonedds volume/env as the arm, command `[ros2, launch, kinova_gen3_panel, panel.launch.py]`, `ros_node_name: arm_panel`, params `port: 8090`)

- No profile changes. If sheppy can't start a node that no profile selects, ask Swapnil before adding a profile.

- [ ] **Step 1:** Run `python3 scripts/validate_manifest.py` and `pytest tests/test_manifest.py`. Expected: pass.

- [ ] **Step 2:** Commit, push, open a draft PR against `dev`. Note in it that the image needs the panel merged and a nightly built.

### Task 15: Whole-branch review and PRs

- [ ] **Step 1:** Run the full host unit suite, the container colcon test, `e2e_sim.py` and pre-commit on all changed files, and paste the outputs into the PR notes.
- [ ] **Step 2:** Get a fresh reviewer (superpowers:requesting-code-review) and fix the findings.
- [ ] **Step 3:** Push `feat/arm-test-panel` and open a draft PR against `dev`. The body covers: what it adds, the measured stop latencies, the CPU and timing numbers (sim, labelled), the attended checklist, the links to the cuRobo and deployments PRs, and the open questions. Run the body through unslop first.
