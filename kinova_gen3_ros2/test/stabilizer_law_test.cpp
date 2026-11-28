#include <gtest/gtest.h>
#include <cmath>
#include "kinova_gen3_ros2/stabilizer_law.h"
using kinova_gen3_ros2::StabilizerLaw;
using Eigen::Vector3d;

namespace {
constexpr double kDt = 0.005; // 200 Hz
constexpr double kDeg = 3.14159265358979323846 / 180.0;
const Vector3d kRest(0.0, 0.0, -9.81); // April's sign: up = -a/|a| = +z

kinova::Pose start_pose() {
  kinova::Pose p;
  p.p = Vector3d(0.4, -0.1, 0.3);
  // A grasp that is NOT tool-Y-up, so recording "object up" matters.
  p.R = Eigen::Quaterniond(
      Eigen::AngleAxisd(0.7, Vector3d(1, 2, 3).normalized()));
  return p;
}
double angle(const Eigen::Quaterniond &a, const Eigen::Quaterniond &b) {
  return a.angularDistance(b);
}
// Settle the filters at `a` for `s` seconds, idle.
void settle(StabilizerLaw &law, const Vector3d &a, double s,
            const Vector3d &g = Vector3d::Zero()) {
  for (double t = 0; t < s; t += kDt)
    law.observe(a, g, kDt);
}
// Object up now, given the start pose and a target: R * R0^T * u0.
Vector3d object_up(const kinova::Pose &start, const kinova::Pose &target,
                   const Vector3d &u0) {
  return target.R * (start.R.inverse() * u0);
}
} // namespace

TEST(StabilizerLaw, StillChairHoldsStartPose) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  settle(law, kRest, 2.0);
  const auto s = start_pose();
  law.start(s);
  kinova::Pose out;
  for (int i = 0; i < 400; ++i) {
    law.observe(kRest, Vector3d::Zero(), kDt);
    out = law.step(kDt);
  }
  EXPECT_LT(angle(out.R, s.R), 1e-9);
  EXPECT_TRUE(out.p.isApprox(s.p));
  EXPECT_FALSE(law.at_limit());
}

TEST(StabilizerLaw, FirstTargetIsTheStartPose) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  settle(law, kRest, 2.0);
  const auto s = start_pose();
  law.start(s);
  // A big step in acceleration on the very first tick.
  law.observe(Vector3d(-4.0, 0, -9.81), Vector3d::Zero(), kDt);
  const auto out = law.step(kDt);
  EXPECT_LT(angle(out.R, s.R), 1e-3);
}

TEST(StabilizerLaw, BrakingTiltsObjectUpTowardMeasuredUp) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  settle(law, kRest, 2.0);
  const auto s = start_pose();
  law.start(s);
  const Vector3d a(-3.0, 0.0, -9.81); // 17 deg: inside the tilt limit
  kinova::Pose out;
  for (int i = 0; i < 300; ++i) { // 1.5 s
    law.observe(a, Vector3d::Zero(), kDt);
    out = law.step(kDt);
  }
  const Vector3d u = -a.normalized();
  const Vector3d uo = object_up(s, out, Vector3d::UnitZ());
  EXPECT_LT(std::acos(std::clamp(uo.dot(u), -1.0, 1.0)), 1.0 * kDeg);
  EXPECT_NEAR(law.tilt_rad(), std::atan2(3.0, 9.81), 1.0 * kDeg);
  EXPECT_TRUE(out.p.isApprox(s.p)); // position held
}

TEST(StabilizerLaw, MountRotationIsApplied) {
  // Base tilted 30 deg about mount y (flatbot). At rest the base reads gravity
  // in its own frame; a base-frame x acceleration must tilt about mount axes.
  const Eigen::Matrix3d R_mb =
      Eigen::AngleAxisd(30 * kDeg, Vector3d::UnitY()).toRotationMatrix();
  StabilizerLaw law(R_mb);
  const Vector3d rest_base = R_mb.transpose() * Vector3d(0, 0, -9.81);
  settle(law, rest_base, 2.0);
  EXPECT_TRUE(law.up().isApprox(Vector3d::UnitZ(), 1e-6));
  const auto s = start_pose();
  law.start(s);
  const Vector3d a_mount(-3.0, 0.0, -9.81);
  kinova::Pose out;
  for (int i = 0; i < 300; ++i) {
    law.observe(R_mb.transpose() * a_mount, Vector3d::Zero(), kDt);
    out = law.step(kDt);
  }
  const Vector3d uo = object_up(s, out, Vector3d::UnitZ());
  EXPECT_LT(std::acos(std::clamp(uo.dot(-a_mount.normalized()), -1.0, 1.0)),
            1.0 * kDeg);
}

TEST(StabilizerLaw, TiltLimitHolds) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  settle(law, kRest, 2.0);
  const auto s = start_pose();
  law.start(s);
  const Vector3d a(-9.81, 0.0, -9.81); // 45 deg
  kinova::Pose out;
  for (int i = 0; i < 600; ++i) {
    law.observe(a, Vector3d::Zero(), kDt);
    out = law.step(kDt);
    ASSERT_LE(angle(out.R, s.R), 25.0 * kDeg + 1e-9);
  }
  EXPECT_TRUE(law.at_limit());
  EXPECT_NEAR(law.tilt_rad(), 25.0 * kDeg, 1e-6);
  // Back inside the limit: it leaves it.
  for (int i = 0; i < 600; ++i) {
    law.observe(kRest, Vector3d::Zero(), kDt);
    out = law.step(kDt);
  }
  EXPECT_FALSE(law.at_limit());
  EXPECT_LT(angle(out.R, s.R), 1.0 * kDeg);
}

TEST(StabilizerLaw, RateLimitHolds) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  settle(law, kRest, 2.0);
  const auto s = start_pose();
  law.start(s);
  kinova::Pose prev = s;
  // A violent swing: up flips 20 deg each way every 0.2 s, plus a large gyro.
  for (int i = 0; i < 800; ++i) {
    const double sign = ((i / 40) % 2) ? 1.0 : -1.0;
    law.observe(Vector3d(sign * 3.6, 0.0, -9.81), Vector3d(0, sign * 3.0, 0),
                kDt);
    const auto out = law.step(kDt);
    ASSERT_LE(angle(out.R, prev.R), 1.5 * kDt + 1e-9) << "tick " << i;
    prev = out;
  }
}

TEST(StabilizerLaw, RampInIsSmooth) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  settle(law, kRest, 2.0);
  const auto s = start_pose();
  law.start(s);
  const Vector3d a(-3.0, 0.0, -9.81);
  kinova::Pose prev = s;
  double prev_step = 0.0;
  for (int i = 0; i < 20; ++i) { // first 0.1 s: steps grow from ~0
    law.observe(a, Vector3d::Zero(), kDt);
    const auto out = law.step(kDt);
    const double d = angle(out.R, prev.R);
    if (i == 0)
      EXPECT_LT(d, 1e-3);
    EXPECT_GE(d, prev_step - 1e-12);
    prev_step = d;
    prev = out;
  }
}

TEST(StabilizerLaw, NoYawFromAChairTurn) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  settle(law, kRest, 2.0);
  const auto s = start_pose();
  law.start(s);
  kinova::Pose out;
  for (int i = 0; i < 400; ++i) {
    law.observe(kRest, Vector3d(0, 0, 0.8), kDt); // turning about up
    out = law.step(kDt);
  }
  EXPECT_LT(angle(out.R, s.R), 1e-9);
}

TEST(StabilizerLaw, GyroFeedforwardFollowsAChairPitch) {
  // The chair pitches about base y: the gyro alone (before the accelerometer
  // catches up) turns the object the opposite way, about the same axis.
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  settle(law, kRest, 2.0);
  const auto s = start_pose();
  law.start(s);
  for (int i = 0; i < 200; ++i) { // past the ramp
    law.observe(kRest, Vector3d::Zero(), kDt);
    law.step(kDt);
  }
  law.observe(kRest, Vector3d(0, 0.5, 0), kDt);
  const auto out = law.step(kDt);
  const Eigen::AngleAxisd d(out.R * s.R.inverse());
  EXPECT_GT(d.angle(), 0.0);
  EXPECT_LT(d.axis().dot(Vector3d::UnitY()), -0.99);
}

TEST(StabilizerLaw, RejectsZeroAcceleration) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  EXPECT_FALSE(law.observe(Vector3d(0, 0, 0.1), Vector3d::Zero(), kDt));
  EXPECT_FALSE(law.usable());
  EXPECT_FALSE(law.observe(Vector3d(NAN, 0, -9.81), Vector3d::Zero(), kDt));
}

TEST(StabilizerLaw, GyroBiasLearnedWhileStillAndFrozenInASession) {
  StabilizerLaw law(Eigen::Matrix3d::Identity());
  const Vector3d bias(0.02, -0.01, 0.005);
  settle(law, kRest, 15.0, bias);
  EXPECT_TRUE(law.gyro_bias().isApprox(bias, 1e-3));
  law.start(start_pose());
  settle(law, kRest, 5.0, Vector3d::Zero());
  EXPECT_TRUE(law.gyro_bias().isApprox(bias, 1e-3)); // frozen while in session
}
