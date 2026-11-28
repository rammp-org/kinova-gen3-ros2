// kinova_gen3_ros2/include/kinova_gen3_ros2/stabilizer_law.h
#pragma once
#include <Eigen/Geometry>
#include "kinova_lowlevel/cartesian_types.h"
namespace kinova_gen3_ros2 {

// April's cup law (Demo-Software cup_stabilizer.py) on a pose target: keep the
// held object's "up" pointed along up = -a/|a| from the arm base IMU, with a PD
// law on the tilt error and the gyro rate, no yaw, position held. Pure: no ROS,
// no core ports, no threads, no clock; the caller passes dt.
//
// Frames: the IMU reports in the arm base frame; poses are in arm_mount (the
// model root). R_mount_base is the URDF's fixed arm_mount -> arm_base_link
// rotation, so base-frame vectors are expressed in arm_mount before use.
struct StabilizerLawConfig {
  double kp = 8.0; // 1/s, on the tilt error (April)
  double kd = 1.0; // on the chair's tilt rate (April)
  double max_tilt_rad = 25.0 * 3.14159265358979323846 / 180.0;
  double max_rate_rad_s = 1.5;
  double ramp_s = 0.5;        // correction ramps in over this at start
  double accel_lpf_hz = 15.0; // light filter on the acceleration the law uses
  double start_lpf_s = 0.5;   // slow filter "object up" is recorded against
  double bias_lpf_s = 2.0;    // gyro bias estimate, while still and idle
  double min_accel = 2.0;     // |a| below this (m/s^2): up is unusable
};

class StabilizerLaw {
public:
  StabilizerLaw(const Eigen::Matrix3d &R_mount_base,
                StabilizerLawConfig cfg = {});

  // Every tick, in a session or not. Filters the acceleration and, while idle
  // and still, learns the gyro bias. Returns usable(): false when an input is
  // not finite or |a| is below min_accel.
  bool observe(const Eigen::Vector3d &accel_base,
               const Eigen::Vector3d &gyro_base, double dt);
  bool usable() const { return usable_; }

  // Start a session at the measured EE pose: holds ee.p, and records which
  // direction of the object is "up" now (against the slow-filtered up), so the
  // grasp does not matter. The first step() returns ee.
  void start(const kinova::Pose &ee);
  // The next target. Call only between start() and stop(), after observe().
  kinova::Pose step(double dt);
  void stop() { in_session_ = false; }

  double tilt_rad() const; // the correction's angle from the start orientation
  bool at_limit() const { return at_limit_; }
  Eigen::Vector3d gyro_bias() const { return bias_; }
  // up = -a/|a| from the filtered acceleration, in arm_mount.
  Eigen::Vector3d up() const;

private:
  Eigen::Matrix3d R_mb_;
  StabilizerLawConfig cfg_;
  bool primed_ = false, usable_ = false, in_session_ = false;
  bool at_limit_ = false;
  Eigen::Vector3d a_f_ = Eigen::Vector3d::Zero();    // base frame
  Eigen::Vector3d a_slow_ = Eigen::Vector3d::Zero(); // base frame
  Eigen::Vector3d gyro_ = Eigen::Vector3d::Zero();   // base frame, last
  Eigen::Vector3d bias_ = Eigen::Vector3d::Zero();   // base frame
  // Session.
  Eigen::Vector3d p0_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R0_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d u0_ = Eigen::Vector3d::UnitZ(); // object up at start, mount
  Eigen::Matrix3d Rc_ = Eigen::Matrix3d::Identity(); // target = Rc_ * R0_
  double t_ = 0.0;
};
} // namespace kinova_gen3_ros2
