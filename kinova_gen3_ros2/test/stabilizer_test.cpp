// The stabilizer's state machine against a REAL Arbiter (so ownership,
// generation and the disabled-mode admission rule are core's own) over a
// recording downstream that stands in for the Supervisor. Driven by tick() on
// simulated time; no ROS, no threads.
#include <gtest/gtest.h>
#include <mutex>
#include <string>
#include <vector>
#include "kinova_gen3_ros2/stabilizer.h"
#include "kinova_lowlevel/interface/arbiter.h"
#include "fake_stabilizer_downstream.h"
using namespace kinova::interface;
using kinova_gen3_ros2::ControlEnded;
using kinova_gen3_ros2::Stabilizer;
using kinova_gen3_ros2::StabilizerPhase;
using Eigen::Vector3d;

namespace {
constexpr double kDt = 0.005;
const Vector3d kRest(0.0, 0.0, -9.81);

class StabilizerTest : public ::testing::Test {
public:
  FakeStabilizerDownstream down;
  Arbiter arb{down, down, down, ArbitrationMode::kDisabled, 42};
  Token retained{}; // what ArbitrationServer would retain
  bool link = true;
  bool refuse_guard = false;
  size_t guarded_calls = 0;
  kinova::JointFeedback fb;
  double t = 100.0;
  std::vector<std::string> logs;
  std::unique_ptr<Stabilizer> stab;

  void SetUp() override {
    fb.base_imu.accel = kRest;
    fb.base_imu.valid = true;
    kinova_gen3_ros2::StabilizerPorts p{
        arb,
        arb,
        down,
        [this](const std::string &id) -> std::optional<GrantResult> {
          const auto s = arb.status();
          if (s.owned || s.estopped)
            return std::nullopt;
          const auto r = arb.grant(id);
          if (!r.accepted)
            return std::nullopt;
          retained = r.token;
          return r;
        },
        [this](const Token &tok) {
          if (!arb.status().owned || tok != retained)
            return false;
          arb.revoke();
          return true;
        },
        [this](const Token &tok, const std::function<void()> &f) {
          ++guarded_calls;
          if (refuse_guard || !arb.status().owned || tok != retained)
            return false;
          f();
          return true;
        },
        [this] { return link; },
        [this](kinova::JointFeedback &out) {
          out = fb;
          return true;
        },
        [this](const std::string &m) { logs.push_back(m); }};
    stab = std::make_unique<Stabilizer>(p, Eigen::Matrix3d::Identity());
  }
  void run(double s) {
    for (double end = t + s; t < end; t += kDt)
      stab->tick(t);
  }
  // Someone acquires and releases normally (/release_control).
  void owner_uses_and_releases(const std::string &who = "orchestrator") {
    retained = arb.grant(who).token;
    run(0.05);
    arb.revoke();
    stab->on_control_ended(ControlEnded::kReleased, t);
  }
  // A world-state answer to a request sent now.
  void answer(bool held) { stab->on_world_state(held, t + 1e-6); }
  void seize(const std::string &who) { retained = arb.grant(who).token; }
  void arm_and_start() {
    owner_uses_and_releases();
    run(0.1);
    answer(true);
    run(0.1);
    ASSERT_EQ(down.count("open"), 1u);
    ASSERT_TRUE(stab->report().holds_arm);
  }
  StabilizerPhase phase() const { return stab->report().phase; }
};
} // namespace

TEST_F(StabilizerTest, StaysOffWithoutWorldState) {
  owner_uses_and_releases();
  run(3.0);
  EXPECT_EQ(down.count("open"), 0u);
  EXPECT_EQ(phase(), StabilizerPhase::kIdle);
  EXPECT_FALSE(arb.status().owned);
  stab->on_world_state_lost(t);
  run(1.0);
  EXPECT_EQ(down.count("open"), 0u);
}

// No orchestrator at the release: when it comes up later saying held, that
// release does not count (nothing was known held when it happened).
TEST_F(StabilizerTest, AReleaseWithNoWorldStateDoesNotArmLater) {
  owner_uses_and_releases();
  run(0.1);
  stab->on_world_state_lost(t); // poll after the release: no service
  run(1.0);
  answer(true); // the orchestrator is up now
  run(1.0);
  EXPECT_EQ(down.count("open"), 0u);
}

TEST_F(StabilizerTest, StartsWhenReleasedHeldFreeAndHealthy) {
  arm_and_start();
  const auto st = arb.status();
  EXPECT_TRUE(st.owned);
  EXPECT_EQ(st.owner_id, Stabilizer::kOwnerId);
  EXPECT_EQ(down.contact.profile, ContactProfile::kLoose);
  EXPECT_FALSE(down.poses.empty());
  EXPECT_EQ(phase(), StabilizerPhase::kStabilizing);
}

TEST_F(StabilizerTest, EachConditionAloneBlocksTheStart) {
  struct Case {
    const char *name;
    std::function<void(StabilizerTest &)> spoil;
  };
  const std::vector<Case> cases = {
      {"disabled", [](StabilizerTest &f) { f.stab->set_enabled(false); }},
      {"not held", [](StabilizerTest &f) { f.answer(false); }},
      {"e-stop", [](StabilizerTest &f) { f.arb.estop(); }},
      {"link down", [](StabilizerTest &f) { f.link = false; }},
      {"contact latched",
       [](StabilizerTest &f) {
         f.down.contact.status.phase = kinova::ContactPhase::kLatched;
       }},
      {"imu invalid", [](StabilizerTest &f) { f.fb.base_imu.valid = false; }},
      {"owned", [](StabilizerTest &f) { f.seize("panel"); }},
  };
  for (const auto &c : cases) {
    struct Fresh : StabilizerTest {
      void TestBody() override {}
    } f;
    f.SetUp();
    f.owner_uses_and_releases();
    f.run(0.1);
    c.spoil(f);
    f.answer(c.name == std::string("not held") ? false : true);
    f.run(1.0);
    EXPECT_EQ(f.down.count("open"), 0u) << c.name;
    EXPECT_FALSE(f.stab->report().holds_arm) << c.name;
  }
}

TEST_F(StabilizerTest, ArmsOnlyOnAnAnswerRequestedAfterTheRelease) {
  const double before = t;
  run(0.2);
  owner_uses_and_releases();
  stab->on_world_state(true, before); // stale: sent before the release
  run(1.0);
  EXPECT_EQ(down.count("open"), 0u);
  answer(true);
  run(0.1);
  EXPECT_EQ(down.count("open"), 1u);
}

TEST_F(StabilizerTest, StartupRevokeAndEstopDoNotArm) {
  answer(true); // held, but nobody ever released: startup
  run(1.0);
  EXPECT_EQ(down.count("open"), 0u);
  EXPECT_EQ(stab->report().detail,
            "waiting: armed by the next /release_control");

  owner_uses_and_releases();
  stab->on_control_ended(ControlEnded::kRevoked, t);
  answer(true);
  run(1.0);
  EXPECT_EQ(down.count("open"), 0u);

  owner_uses_and_releases();
  stab->on_control_ended(ControlEnded::kEstopped, t);
  answer(true);
  run(1.0);
  EXPECT_EQ(down.count("open"), 0u);
}

TEST_F(StabilizerTest, TakenStopsAtOnceAndDoesNotRetake) {
  arm_and_start();
  run(0.5);
  seize("panel"); // disabled mode: our token would still be admitted
  const size_t sent = down.poses.size();
  const size_t closes = down.count("close");
  stab->tick(t += kDt);
  EXPECT_EQ(down.poses.size(), sent) << "a setpoint after the seizure";
  EXPECT_EQ(down.count("close"), closes) << "closing now could end theirs";
  EXPECT_FALSE(stab->report().holds_arm);
  EXPECT_EQ(arb.status().owner_id, "panel"); // not released from under them
  EXPECT_NE(stab->report().last_stop.find("'panel' took the arm"),
            std::string::npos);
  // The panel lets go without a normal release (revoked): no retake.
  arb.revoke();
  stab->on_control_ended(ControlEnded::kRevoked, t);
  answer(true);
  run(2.0);
  EXPECT_EQ(down.count("open"), 1u);
  // Only a normal release, then held, starts it again.
  owner_uses_and_releases("panel");
  answer(true);
  run(0.1);
  EXPECT_EQ(down.count("open"), 2u);
}

TEST_F(StabilizerTest, RestoresTheProfileAfterASeizure) {
  arm_and_start();
  seize("panel");
  stab->tick(t += kDt);
  EXPECT_EQ(down.contact.profile, ContactProfile::kDefault);
}

TEST_F(StabilizerTest, LeavesTheSeizersOwnProfileAlone) {
  arm_and_start();
  seize("panel");
  down.contact.profile = ContactProfile::kSensitive; // set before our tick
  stab->tick(t += kDt);
  EXPECT_EQ(down.contact.profile, ContactProfile::kSensitive);
}

TEST_F(StabilizerTest, EaseOutHoldsTheLastTargetThenLetsGo) {
  arm_and_start();
  fb.base_imu.accel = Vector3d(-3.0, 0, -9.81); // braking: it tilts
  run(1.0);
  ASSERT_GT(stab->report().tilt_deg, 5.0);
  const kinova::Pose last = down.poses.back();
  answer(false); // the object was put down
  const size_t from = down.poses.size();
  run(0.45);
  EXPECT_EQ(phase(), StabilizerPhase::kEasingOut);
  for (size_t i = from; i < down.poses.size(); ++i) {
    EXPECT_TRUE(down.poses[i].p.isApprox(last.p));
    EXPECT_LT(down.poses[i].R.angularDistance(last.R), 1e-12);
  }
  run(0.1);
  EXPECT_EQ(down.count("close"), 1u);
  EXPECT_FALSE(arb.status().owned);
  EXPECT_EQ(down.contact.profile, ContactProfile::kDefault);
  EXPECT_EQ(phase(), StabilizerPhase::kIdle);
  // Its own release did not re-arm it.
  answer(true);
  run(1.0);
  EXPECT_EQ(down.count("open"), 1u);
}

TEST_F(StabilizerTest, ParameterOffEasesOut) {
  arm_and_start();
  stab->set_enabled(false);
  run(0.6);
  EXPECT_EQ(down.count("close"), 1u);
  EXPECT_EQ(phase(), StabilizerPhase::kOff);
}

TEST_F(StabilizerTest, InvalidImuEasesOut) {
  arm_and_start();
  fb.base_imu.valid = false;
  run(0.1);
  EXPECT_EQ(phase(), StabilizerPhase::kEasingOut);
  run(0.5);
  EXPECT_FALSE(arb.status().owned);
  EXPECT_EQ(down.count("close"), 1u);
}

TEST_F(StabilizerTest, CoreClosedStreamEndsAndReleases) {
  arm_and_start();
  down.open = false; // deadline expiry or an IK fault, torn down by core
  stab->tick(t += kDt);
  EXPECT_FALSE(arb.status().owned);
  EXPECT_FALSE(stab->report().holds_arm);
  EXPECT_EQ(down.contact.profile, ContactProfile::kDefault);
  run(1.0);
  EXPECT_EQ(down.count("open"), 1u); // disarmed
}

TEST_F(StabilizerTest, EstopAndLinkLossEndAtOnce) {
  arm_and_start();
  arb.estop();
  const size_t sent = down.poses.size();
  stab->tick(t += kDt);
  EXPECT_EQ(down.poses.size(), sent);
  EXPECT_FALSE(stab->report().holds_arm);
  arb.estop_clear();
  answer(true);
  run(1.0);
  EXPECT_EQ(down.count("open"), 1u); // an e-stop release does not arm
}

TEST_F(StabilizerTest, OpenRefusedReleasesAndDisarms) {
  down.accept_open = false;
  owner_uses_and_releases();
  answer(true);
  run(1.0);
  EXPECT_EQ(down.count("open"), 1u); // tried once, not in a loop
  EXPECT_FALSE(arb.status().owned);
  EXPECT_EQ(down.contact.profile, ContactProfile::kDefault);
  EXPECT_NE(stab->report().last_stop.find("stream refused"), std::string::npos);
}

TEST_F(StabilizerTest, NoStepInTheTargetAtStart) {
  owner_uses_and_releases();
  answer(true);
  fb.base_imu.accel = Vector3d(-4.0, 0, -9.81); // already braking hard
  run(1.0);
  ASSERT_GT(down.poses.size(), 10u);
  EXPECT_TRUE(down.poses.front().p.isApprox(down.ee.p));
  EXPECT_LT(down.poses.front().R.angularDistance(down.ee.R), 1e-3);
  for (size_t i = 1; i < down.poses.size(); ++i)
    ASSERT_LE(down.poses[i].R.angularDistance(down.poses[i - 1].R),
              1.5 * kDt + 1e-9)
        << i;
}

TEST_F(StabilizerTest, ContactDetectionOffNeedsNoProfile) {
  down.contact.enabled = false;
  arm_and_start();
  EXPECT_TRUE(down.profile_sets.empty());
}

// A session it ended itself disarms it: turning the parameter back on, or the
// IMU coming back, must not start it again without a new release.
TEST_F(StabilizerTest, ASelfEndedSessionDoesNotRestartOnItsOwn) {
  arm_and_start();
  stab->set_enabled(false);
  run(0.6);
  stab->set_enabled(true);
  run(1.0);
  EXPECT_EQ(down.count("open"), 1u);

  owner_uses_and_releases();
  answer(true);
  run(0.1);
  ASSERT_EQ(down.count("open"), 2u);
  fb.base_imu.valid = false;
  run(0.6);
  fb.base_imu.valid = true;
  run(1.0);
  EXPECT_EQ(down.count("open"), 2u);
}

// Review findings (2026-11-28).

// A poll sent BEFORE the release that answers held=false after it must not
// cancel the pending arm: the fresh answer still arms it.
TEST_F(StabilizerTest, AStaleNotHeldAnswerDoesNotCancelTheRelease) {
  const double before = t;
  run(0.1);
  owner_uses_and_releases();
  stab->on_world_state(false, before); // late answer to a pre-release poll
  stab->on_world_state_lost(before);   // and a pre-release poll timing out
  answer(true);
  run(0.1);
  EXPECT_EQ(down.count("open"), 1u);
}

// ...but a release does not stay pending forever.
TEST_F(StabilizerTest, AReleaseArmsOnlyWithinTheWindow) {
  const double before = t;
  run(0.1);
  owner_uses_and_releases();
  stab->on_world_state_lost(before);
  run(Stabilizer::kArmWindowS + 0.5);
  answer(true);
  run(0.5);
  EXPECT_EQ(down.count("open"), 0u);
}

// A release delivered after an e-stop (reordered) must not survive the stop.
TEST_F(StabilizerTest, AnEstopDisarmsEvenIfTheReleaseArrivesAfterIt) {
  retained = arb.grant("orchestrator").token;
  arb.revoke();
  arb.estop();
  stab->on_control_ended(ControlEnded::kEstopped, t);
  stab->on_control_ended(ControlEnded::kReleased, t); // reordered
  run(0.1);
  arb.estop_clear();
  answer(true);
  run(1.0);
  EXPECT_EQ(down.count("open"), 0u);
}

// An untokened motion in disabled mode: never take the arm while it moves.
TEST_F(StabilizerTest, DoesNotStartWhileTheArmMoves) {
  owner_uses_and_releases();
  fb.qd[3] = 0.2;
  answer(true);
  run(1.0);
  EXPECT_EQ(down.count("open"), 0u);
  EXPECT_FALSE(arb.status().owned);
  EXPECT_EQ(stab->report().detail, "waiting: the arm is moving");
  fb.qd.setZero();
  run(0.1);
  EXPECT_EQ(down.count("open"), 1u);
}

// Every stream call goes through the ownership guard: once someone else owns
// the arm, nothing of ours reaches the stream even in disabled mode.
TEST_F(StabilizerTest, StreamCallsGoThroughTheOwnershipGuard) {
  arm_and_start();
  const size_t guarded = guarded_calls;
  run(0.1);
  EXPECT_GT(guarded_calls, guarded);
  refuse_guard = true; // as if a seizure landed just before the call
  const size_t sent = down.poses.size();
  run(0.6);
  EXPECT_EQ(down.poses.size(), sent);
  EXPECT_EQ(down.count("close"), 0u);
}
