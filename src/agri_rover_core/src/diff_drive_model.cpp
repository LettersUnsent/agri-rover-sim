#include "agri_rover_core/diff_drive_model.hpp"

#include <algorithm>
#include <cmath>

namespace agri_rover {

DiffDriveModel::DiffDriveModel(const DiffDriveLimits& limits) : limits_(limits) {}

void DiffDriveModel::reset(const Pose2D& pose) {
  pose_ = pose;
  velocity_ = Twist2D{0.0, 0.0};
  left_wheel_angle_ = 0.0;
  right_wheel_angle_ = 0.0;
}

void DiffDriveModel::halt() {
  velocity_ = Twist2D{0.0, 0.0};
}

void DiffDriveModel::step(const Twist2D& command, double dt) {
  if (dt <= 0.0) {
    return;
  }

  const double target_v = std::clamp(command.linear, limits_.min_linear_vel, limits_.max_linear_vel);
  const double target_w = std::clamp(command.angular, -limits_.max_angular_vel, limits_.max_angular_vel);

  const double max_dv = limits_.max_linear_accel * dt;
  const double max_dw = limits_.max_angular_accel * dt;

  velocity_.linear += std::clamp(target_v - velocity_.linear, -max_dv, max_dv);
  velocity_.angular += std::clamp(target_w - velocity_.angular, -max_dw, max_dw);

  const double v = velocity_.linear;
  const double w = velocity_.angular;

  if (std::abs(w) < 1e-6) {
    pose_.x += v * std::cos(pose_.yaw) * dt;
    pose_.y += v * std::sin(pose_.yaw) * dt;
  } else {
    const double next_yaw = pose_.yaw + w * dt;
    const double r = v / w;
    pose_.x += r * (std::sin(next_yaw) - std::sin(pose_.yaw));
    pose_.y += r * (std::cos(pose_.yaw) - std::cos(next_yaw));
    pose_.yaw = normalizeAngle(next_yaw);
  }

  const double v_left = v - 0.5 * w * limits_.wheel_separation;
  const double v_right = v + 0.5 * w * limits_.wheel_separation;
  left_wheel_angle_ = normalizeAngle(left_wheel_angle_ + (v_left / limits_.wheel_radius) * dt);
  right_wheel_angle_ = normalizeAngle(right_wheel_angle_ + (v_right / limits_.wheel_radius) * dt);
}

}  // namespace agri_rover
