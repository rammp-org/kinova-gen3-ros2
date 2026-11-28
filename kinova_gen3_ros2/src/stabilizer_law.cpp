// kinova_gen3_ros2/src/stabilizer_law.cpp
#include "kinova_gen3_ros2/stabilizer_law.h"
#include <algorithm>
#include <cmath>
namespace kinova_gen3_ros2 {
namespace {
constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
// Thresholds for "the chair is still" while learning the gyro bias.
constexpr double kStillAccel = 0.3; // m/s^2, fast vs slow filtered accel
constexpr double kStillGyro = 0.1;  // rad/s, debiased rate
} // namespace

StabilizerLaw::StabilizerLaw(const Eigen::Matrix3d &R_mount_base,
                             StabilizerLawConfig cfg)
    : R_mb_(R_mount_base), cfg_(cfg) {}

bool StabilizerLaw::observe(const Eigen::Vector3d &accel_base,
                            const Eigen::Vector3d &gyro_base, double dt) {
  if (!accel_base.allFinite() || !gyro_base.allFinite() || !(dt > 0.0)) {
    usable_ = false;
    return false;
  }
  if (!primed_) {
    a_f_ = a_slow_ = accel_base;
    primed_ = true;
  } else {
    const double af = 1.0 - std::exp(-dt * kTwoPi * cfg_.accel_lpf_hz);
    const double as = 1.0 - std::exp(-dt / cfg_.start_lpf_s);
    a_f_ += af * (accel_base - a_f_);
    a_slow_ += as * (accel_base - a_slow_);
  }
  gyro_ = gyro_base;
  if (!in_session_ && (a_f_ - a_slow_).norm() < kStillAccel &&
      (gyro_base - bias_).norm() < kStillGyro) {
    const double ab = 1.0 - std::exp(-dt / cfg_.bias_lpf_s);
    bias_ += ab * (gyro_base - bias_);
  }
  usable_ = a_f_.norm() >= cfg_.min_accel && a_slow_.norm() >= cfg_.min_accel;
  return usable_;
}

Eigen::Vector3d StabilizerLaw::up() const {
  return R_mb_ * (-a_f_.normalized());
}

void StabilizerLaw::start(const kinova::Pose &ee) {
  p0_ = ee.p;
  R0_ = ee.R.normalized().toRotationMatrix();
  u0_ = R_mb_ * (-a_slow_.normalized());
  Rc_.setIdentity();
  t_ = 0.0;
  at_limit_ = false;
  in_session_ = true;
}

kinova::Pose StabilizerLaw::step(double dt) {
  t_ += dt;
  const double s = std::min(1.0, t_ / cfg_.ramp_s);
  const Eigen::Vector3d u = up();
  const Eigen::Vector3d uo = Rc_ * u0_; // object up now
  // Tilt error: the rotation taking the object's up onto u, as a rotation
  // vector. Perpendicular to both, so it never yaws about either.
  const Eigen::Vector3d c = uo.cross(u);
  Eigen::Vector3d err = Eigen::Vector3d::Zero();
  if (c.norm() > 1e-12)
    err = c.normalized() * std::atan2(c.norm(), uo.dot(u));
  // The chair's own rotation turns u by -w x u in the mount frame; follow it.
  // Its component about u is yaw: dropped.
  Eigen::Vector3d ff = -(R_mb_ * (gyro_ - bias_));
  ff -= u * u.dot(ff);
  Eigen::Vector3d w = s * (cfg_.kp * err + cfg_.kd * ff);
  const double wn = w.norm();
  if (wn > cfg_.max_rate_rad_s)
    w *= cfg_.max_rate_rad_s / wn;
  if (w.norm() * dt > 0.0)
    Rc_ = Eigen::AngleAxisd(w.norm() * dt, w.normalized()).toRotationMatrix() *
          Rc_;
  const Eigen::AngleAxisd aa(Rc_);
  at_limit_ = aa.angle() >= cfg_.max_tilt_rad;
  if (aa.angle() > cfg_.max_tilt_rad)
    Rc_ = Eigen::AngleAxisd(cfg_.max_tilt_rad, aa.axis()).toRotationMatrix();
  kinova::Pose out;
  out.p = p0_;
  out.R = Eigen::Quaterniond(Rc_ * R0_).normalized();
  return out;
}

double StabilizerLaw::tilt_rad() const {
  return Eigen::AngleAxisd(Rc_).angle();
}
} // namespace kinova_gen3_ros2
