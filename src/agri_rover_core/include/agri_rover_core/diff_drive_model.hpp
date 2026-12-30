#pragma once

#include <cmath>

namespace agri_rover {

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Twist2D {
  double linear{0.0};
  double angular{0.0};
};

struct DiffDriveLimits {
  double max_linear_vel{0.95};
  double min_linear_vel{-0.45};
  double max_angular_vel{1.85};
  double max_linear_accel{1.40};
  double max_angular_accel{3.60};
  double wheel_radius{0.10};
  double wheel_separation{0.44};
};

inline double normalizeAngle(double angle) {
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

class DiffDriveModel {
public:
  explicit DiffDriveModel(const DiffDriveLimits& limits = DiffDriveLimits{});

  void reset(const Pose2D& pose);

  // Advances rover pose using acceleration-limited velocity and exact arc integration.
  void step(const Twist2D& command, double dt);

  void setPose(const Pose2D& pose) { pose_ = pose; }
  void halt();

  const Pose2D& pose() const { return pose_; }
  const Twist2D& velocity() const { return velocity_; }
  const DiffDriveLimits& limits() const { return limits_; }
  double leftWheelAngle() const { return left_wheel_angle_; }
  double rightWheelAngle() const { return right_wheel_angle_; }

private:
  DiffDriveLimits limits_;
  Pose2D pose_;
  Twist2D velocity_;
  double left_wheel_angle_{0.0};
  double right_wheel_angle_{0.0};
};

}  // namespace agri_rover
