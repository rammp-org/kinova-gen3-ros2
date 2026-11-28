# Held-Object Stabilization Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** While the arm holds something and nobody has control, the arm node takes the arm itself
and tilts the held object against the chair's measured acceleration (arm base IMU), in impedance,
and lets go the moment anyone else takes the arm.

**Architecture:** The driver passes the base IMU through `JointFeedback` (no RT-loop change). The
node reads it from the feedback Seqlock, publishes `/arm/base_imu`, and runs a stabilizer on its own
200 Hz thread: a pure law (`StabilizerLaw`), a ROS-free state machine (`Stabilizer`: conditions,
arming, acquire, `ee_pose_impedance` stream, loose contact profile, ease-out, release) and a thin ROS
wrapper (`StabilizationServer`: parameter, world-state poll, diagnostics task, thread).

**Tech Stack:** C++17, Eigen, KORTEX 2.8.0 (driver), ROS 2 Humble rclcpp, gtest, jsoncpp (world
state JSON).

**Spec:** `docs/superpowers/specs/2026-11-28-held-object-stabilization-design.md`

## Global Constraints

- Driver change is IMU pass-through only: no change to `compute` or the executor cycle;
  `rt_safety_test` green; benchmark `--csv` before/after with p50/p99/p99.9/max/overruns recorded.
- SI internally; KORTEX angular velocity is deg/s, converted at `KortexTransport::fill_feedback`.
- `/arm/base_imu`: `sensor_msgs/Imu`, best-effort, ~200 Hz, `frame_id` `arm_base_link`,
  `orientation_covariance[0] = -1`.
- Stabilizer: tick ~200 Hz on a normal thread, never the 1 kHz loop; never blocks other node work;
  world-state poll asynchronous, about once a second, `/rammp_orchestrator/get_world_state`.
- Law: `up = -a/|a|` (April's sign; to be confirmed by the on-arm check), expressed in `arm_mount`
  through the URDF's fixed `arm_mount -> arm_base_link` rotation; PD on tilt error + gyro rate,
  Kp = 8, Kd = 1; no yaw; position held.
- Limits: tilt \<= 25 deg from the start orientation (hold at the limit), tilt rate \<= 1.5 rad/s;
  ramp-in 0.5 s; self-initiated end eases onto the last target for 0.5 s before closing.
- Contact: `PROFILE_LOOSE` while it holds the arm, the previous profile restored on letting go;
  detection stays on.
- Gains: impedance session default (`medium`).
- `stabilize_when_holding` parameter, default true.
- No orchestrator => held is false => arm node behaves exactly as today.
- Git: one branch name in both repos (`feat/held-object-stabilization`, CI pairs them); explicit
  `git add` paths; never commit `.hil.yml`; draft PRs against dev, driver first.

## Review Focus

1. **A capability seizes the arm in `arbitration_mode: disabled`.** The Arbiter admits any token in
   disabled mode, so the stabilizer's stale setpoints would still be admitted: it must stop sending
   on the generation change itself, same tick. Test: `Stabilizer.TakenStopsAtOnceAndDoesNotRetake`
   runs in kDisabled.
1. **Seized while in loose contact profile.** The new owner's token is not ours, so the restore goes
   to the Supervisor directly (ungated) and only if the active profile is still the loose one we
   set. Test: `Stabilizer.RestoresProfileAfterSeize`.
1. **Release before the world state says held.** The poll lags a release by up to 1 s; arming waits
   for a world-state answer requested after the release. Test:
   `Stabilizer.ArmsOnlyOnAnswerAfterRelease`.
1. **IMU invalid or |a| near zero (free fall, dead sensor).** No start; mid-session it eases out.
   Test: `Stabilizer.InvalidImuEasesOut`, `StabilizerLaw.RejectsZeroAcceleration`.
1. **Stream torn down by core mid-session (deadline, IK fault, contact halt).** Detected via
   `on_query_stream().open == false`; ends without easing, releases, disarms. Test:
   `Stabilizer.CoreClosedStreamEnds`.

______________________________________________________________________

## Part A: kinova-gen3-driver (`~/atdev/kinova-gen3-driver-base-imu`)

### Task A0: Read-only base IMU check (DONE, 1c62e83)

`apps/base_imu_check.cpp`, KORTEX-only target. Swapnil runs it on abra with the live driver holding
the arm idle. IMU-dependent on-arm work waits for its verdict.

### Task A1: Base IMU in JointFeedback

**Files:**

- Modify: `include/kinova_lowlevel/joint_types.h` (add `BaseImu`, `JointFeedback::base_imu`)
- Modify: `src/kortex_transport.cpp` (`fill_feedback`)
- Modify: `include/kinova_lowlevel/sim_transport.h`, `src/sim_transport.cpp`
- Test: `tests/sim_transport_test.cpp`, `tests/feedback_tap_test.cpp` (flows through the tap)
- Docs: `docs/` page that lists JointFeedback fields; CHANGELOG

**Interfaces:**

- Produces:
  ```cpp
  struct BaseImu {
    Eigen::Vector3d accel = Eigen::Vector3d::Zero();  // m/s^2, arm base frame, as KORTEX reports
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();   // rad/s, arm base frame
    bool valid = false;                               // false: no IMU / non-finite
  };
  JointFeedback::base_imu;  // BaseImu
  void SimTransport::set_base_imu(const BaseImu&);  // lock-free (Seqlock), any one thread
  constexpr double kSimRestAccelZ = -9.81;  // sim at rest: accel = (0, 0, -9.81), gyro 0, valid
  ```
- [ ] Baseline: build dev, run `rt_safety_test` filter + `benchmark_joint_impedance --sim --csv`,
  record p50/p99/p99.9/max/overruns.
- [ ] Failing tests: `SimTransport.BaseImuDefaultsToRest` (accel == (0,0,-9.81), gyro 0, valid);
  `SimTransport.BaseImuInjectionReachesFeedback` (set_base_imu then exchange -> fb.base_imu equals
  it); `FeedbackTap.BaseImuReachesSnapshot`.
- [ ] Implement; Kortex: `accel = imu_acceleration_{x,y,z}`, `gyro = imu_angular_velocity_* * kDeg2Rad`,
  `valid = all six finite`.
- [ ] Tests pass; `rt_safety_test` green; benchmark after; record both in the PR.
- [ ] Commit, push, draft PR (unslop the description).

______________________________________________________________________

## Part B: kinova-gen3-ros2 (this worktree)

### Task B1: `/arm/base_imu`

**Files:** Modify `include/kinova_gen3_ros2/message_mapping.h`, `src/message_mapping.cpp`,
`src/bringup_node.cpp` (one 5 ms wall timer reading `snap`); Test `test/message_mapping_test.cpp`.

**Interfaces:** Produces
`sensor_msgs::msg::Imu to_imu_msg(const kinova::BaseImu&, const builtin_interfaces::msg::Time&, const std::string& frame_id)`;
`kBaseImuTopic = "/arm/base_imu"`, `kBaseImuFrame = "arm_base_link"`.

- [ ] `MessageMapping.ImuMsgCarriesValuesAndUnknownOrientation`: values copied, frame set,
  `orientation_covariance[0] == -1`.
- [ ] Implement; timer publishes only when `fb.base_imu.valid`.

### Task B2: In-process ownership on ArbitrationServer

**Files:** Modify `include/kinova_gen3_ros2/arbitration_server.h`, `src/arbitration_server.cpp`;
Test `test/arbitration_server_test.cpp`.

**Interfaces:** Produces

```cpp
enum class ControlEnded { kReleased, kRevoked, kEstopped };
// Grant only if nobody owns the arm and it is not e-stopped, atomically against the
// /acquire_control, /release_control and /revoke_control handlers. Retains the token like
// on_acquire. nullopt when refused.
std::optional<kinova::interface::GrantResult> acquire_if_free(const std::string& owner_id);
// Release only if `token` is still the retained one (no seizure since). No ControlEnded event.
bool release_if_owner(const kinova::interface::Token& token);
// Called after a successful /release_control (kReleased), /revoke_control (kRevoked) and an
// e-stop engage (kEstopped). Set once, before spinning.
void set_control_ended_listener(std::function<void(ControlEnded)>);
```

A new `own_m_` serializes the three ownership handlers and the two in-process calls. `on_estop` does
not take it (an e-stop never waits); `grant()` refuses while e-stopped anyway.

- [ ] Tests: `AcquireIfFreeRefusesWhenOwned`, `AcquireIfFreeRefusesWhenEstopped`,
  `ReleaseIfOwnerRefusesAfterSeize`, `ListenerSeesReleaseRevokeEstop`,
  `InProcessReleaseFiresNoEvent`.

### Task B3: StabilizerLaw (pure)

**Files:** Create `include/kinova_gen3_ros2/stabilizer_law.h`, `src/stabilizer_law.cpp`; Test
`test/stabilizer_law_test.cpp`.

**Interfaces:** Produces

```cpp
struct StabilizerLawConfig {
  double kp = 8.0, kd = 1.0;
  double max_tilt_rad = 25.0 * M_PI / 180.0, max_rate_rad_s = 1.5;
  double ramp_s = 0.5;
  double accel_lpf_hz = 15.0;   // the law's up
  double start_lpf_s = 0.5;     // the slow up that "object up" is recorded against
  double min_accel = 2.0;       // |a| below this (m/s^2) => up unusable
};
class StabilizerLaw {
 public:
  explicit StabilizerLaw(StabilizerLawConfig = {});
  // Every tick, session or not: filters a (base frame) and tracks gyro bias while still.
  // R_mount_base maps base-frame vectors into arm_mount. Returns false if up is unusable.
  bool observe(const Eigen::Vector3d& accel_base, const Eigen::Vector3d& gyro_base, double dt);
  void start(const kinova::Pose& ee);   // records p, R_start and object-up in the tool frame
  kinova::Pose step(double dt);          // next target; uses the last observe()
  double tilt_rad() const;               // angle of the correction from R_start
  bool at_limit() const;
};
```

Law: `u` = normalized `-R_mb * a_lpf`; `u_obj = R_c * u0` (u0 = slow up at start);
`e = u_obj x u`; `w = s(t) * (kp*e + kd*(-(g - b))_perp_u)`, `g = R_mb*gyro`, `b` = bias;
clamp `|w| <= max_rate`; `R_c = exp(w dt) R_c`; clamp `angle(R_c) <= max_tilt` (scale rotation
vector); target `{p0, R_c * R_start}`; `s(t) = min(1, t/ramp_s)`. Bias: LPF (tau 2 s) of gyro while
not in a session and `|a_lpf - a_slow| < 0.3` and `|g - b| < 0.1`.

- [ ] Tests: `StillChairHoldsStartPose`, `BrakingTiltsObjectUpTowardSpecificForce` (constant
  forward accel -> object up converges to `u` within 1 deg in 1 s), `TiltLimitHolds` (huge accel ->
  tilt \<= 25 deg, `at_limit()`), `RateLimitHolds` (step in up -> per-tick angle step \<= 1.5\*dt),
  `RampInIsSmooth` (first 0.5 s rates scale linearly, no step), `NoYaw` (pure gyro yaw -> R_c
  stays identity), `PositionHeld`, `RejectsZeroAcceleration`, `GyroBiasLearnedWhileStill`.

### Task B4: Stabilizer (ROS-free state machine)

**Files:** Create `include/kinova_gen3_ros2/stabilizer.h`, `src/stabilizer.cpp`; Test
`test/stabilizer_test.cpp` (real `interface::Arbiter` over a recording downstream).

**Interfaces:** Consumes B2's `ControlEnded`, B3's law. Produces

```cpp
struct StabilizerPorts {
  kinova::interface::ArbitrationSink& arb;    // status() only
  kinova::interface::StreamSink& stream;      // the Arbiter: open/close/pose setpoints
  kinova::interface::CommandSink& sup;        // ungated: on_query_state, contact set/query
  std::function<std::optional<kinova::interface::GrantResult>(const std::string&)> acquire_if_free;
  std::function<bool(const kinova::interface::Token&)> release_if_owner;
  std::function<bool()> link_running;
  std::function<bool(kinova::JointFeedback&)> feedback;  // snap.load
};
enum class StabilizerPhase { kOff, kIdle, kWaiting, kStabilizing, kEasingOut };
struct StabilizerReport { StabilizerPhase phase; std::string detail; double tilt_deg; bool at_limit; bool imu_valid; bool holds_arm; };
class Stabilizer {
 public:
  Stabilizer(StabilizerPorts, Eigen::Matrix3d R_mount_base, StabilizerLawConfig = {});
  void set_enabled(bool);                                // the parameter
  void on_control_ended(ControlEnded, double now_s);     // B2 listener
  void on_world_state(bool held, double requested_at_s); // poll answer; requested_at = send time
  void on_world_state_lost();                            // no service / timeout => held false
  void tick(double now_s);                               // the 200 Hz thread
  StabilizerReport report() const;                       // diagnostics, any thread
  static constexpr char kOwnerId[] = "kinova_gen3_node/stabilizer";
};
```

Rules (spec "Runs when", "Arming"): armed only by `kReleased` followed by a held answer requested
after it; disarmed by kRevoked/kEstopped, a held=false answer, a lost world state, link not
running, contact latched, someone else owning, and at construction. Start: enabled && armed &&
held && !owned && !estopped && link running && !latched && imu usable. Start sequence:
acquire_if_free -> remember profile (sup.on_query_contact) -> set kLoose via sup ->
open {kEePose, kImpedance, timeout 0.1 s, session-default gains, token} -> law.start(ee_pose).
Any refusal: undo what was done, disarm, report why. Running: taken (generation changed or not
owned) / estopped / link down / latched / core closed the stream -> stop sending at once, restore
profile if still kLoose, release_if_owner, disarm. Conditions lapse (disabled, not held, imu
unusable) -> ease out (stream frozen last target 0.5 s), close, restore, release, and disarm (the
stabilizer's own release must not re-arm it).

- [ ] Tests: `StaysOffWithoutWorldState`, `StartsOnlyWhenHeldFreeHealthy` (each condition alone
  blocks), `ArmsOnlyOnAnswerAfterRelease`, `RevokeEstopStartupDisarm`,
  `TakenStopsAtOnceAndDoesNotRetake` (kDisabled), `RestoresProfileAfterSeize`,
  `SetsLooseAndRestoresPrevious`, `EaseOutHoldsLastTargetThenReleases`, `CoreClosedStreamEnds`,
  `InvalidImuEasesOut`, `OpenRefusedReleasesAndDisarms`, `NoStepInTargetAtStartOrStop` (first
  setpoint == measured pose; per-tick change bounded).

### Task B5: StabilizationServer (ROS wrapper) + wiring + docs

**Files:** Create `include/kinova_gen3_ros2/stabilization_server.h`,
`src/stabilization_server.cpp`; Modify `src/bringup_node.cpp`, `CMakeLists.txt`, `package.xml`
(`rammp_orchestrator_interfaces`, `libjsoncpp-dev`), `docs/interface.md`, a guide page under
`docs/`, `CHANGELOG.md`; Test `test/stabilization_server_test.cpp` (fake
`/rammp_orchestrator/get_world_state` service).

**Interfaces:** Produces

```cpp
// Pure: true iff snapshot_json parses and gripper.holding is present and not null.
std::optional<bool> parse_holding(const std::string& snapshot_json);  // nullopt: unparseable
class StabilizationServer {
 public:
  StabilizationServer(rclcpp::Node::SharedPtr, Stabilizer&);  // declares stabilize_when_holding
  ~StabilizationServer();                                      // joins the thread
  void start();                                                // spawns the 200 Hz tick thread
  void notify_control_ended(ControlEnded);                     // from the ArbitrationServer listener; polls now
};
```

World-state poll: 10 Hz timer, sends when 1 s has passed or a release asked for one; no service ->
`on_world_state_lost`; an answer older than 3 s -> lost. Diagnostics task `Stabilization` on its
own Updater: OK `off` / `idle` / `waiting: <condition>` / `stabilizing (tilt x deg)`; WARN at the
tilt limit or IMU invalid; KeyValue `holds_arm`.

- [ ] Tests: `ParseHolding*` (null, string, missing key, garbage), `NoOrchestratorStaysOff`,
  `HeldAnswerReachesStabilizer`, `ParameterDisables`, `DiagnosticsSaysHoldsArm`.
- [ ] Wire in bringup (declared after `arbitration_server` and `stream_server`, destroyed first).
- [ ] Docs: interface.md (topic, parameter, diagnostics task, "take control before moving the
  arm"), guide page, CHANGELOG.
- [ ] Full colcon test in the amd64-probe recipe; pre-commit; draft PR.

## On the arm (attended, after the IMU verdict)

IMU axes; chair still, cup held by hand nearby; accelerate/brake; capability takes the arm; panel
takes the arm; does `loose` trip under hard braking. Each motion batch confirmed first. Append to
driver#118.
