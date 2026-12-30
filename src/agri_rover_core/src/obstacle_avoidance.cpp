#include "agri_rover_core/obstacle_avoidance.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace agri_rover {

LocalObstacleAvoider::LocalObstacleAvoider(const AvoidanceConfig& config) : config_(config) {}

void LocalObstacleAvoider::reset() {
  last_avoid_sign_ = 0.0;
}

AvoidanceResult LocalObstacleAvoider::evaluate(const Twist2D& nominal_cmd,
                                               double desired_heading_error,
                                               const std::vector<float>& scan_ranges,
                                               double angle_min,
                                               double angle_increment,
                                               double range_max) {
  AvoidanceResult res;
  res.command = nominal_cmd;
  if (scan_ranges.empty() || angle_increment <= 0.0) {
    return res;
  }

  const double inflated_r = config_.rover_radius + config_.safety_margin;

  struct ScanPoint {
    double x;
    double y;
    double dist;
    double angle;
  };
  std::vector<ScanPoint> front_points;
  front_points.reserve(scan_ranges.size());

  double min_front_cone = range_max;
  double min_corridor_forward = range_max;

  for (size_t i = 0; i < scan_ranges.size(); ++i) {
    const float raw = scan_ranges[i];
    if (!std::isfinite(raw) || raw <= 0.05f) {
      continue;
    }
    const double d = static_cast<double>(raw);
    const double a = normalizeAngle(angle_min + static_cast<double>(i) * angle_increment);
    if (std::abs(a) > 2.25) {  // +-129 deg
      continue;
    }
    // Transform from laser_link into base_link frame.
    const double px = config_.lidar_mount_x + d * std::cos(a);
    const double py = d * std::sin(a);
    const double base_dist = std::hypot(px, py);
    front_points.push_back(ScanPoint{px, py, base_dist, std::atan2(py, px)});

    if (std::abs(a) <= 0.62) {
      min_front_cone = std::min(min_front_cone, d);
    }
    if (px > 0.0 && std::abs(py) < inflated_r) {
      const double hit = px - std::sqrt(std::max(0.0, inflated_r * inflated_r - py * py));
      min_corridor_forward = std::min(min_corridor_forward, std::max(0.0, hit));
    }
  }

  res.min_front_distance = min_front_cone;

  // Fast path: straight corridor ahead is completely clear.
  if (min_corridor_forward > config_.trigger_distance && min_front_cone > 0.68) {
    last_avoid_sign_ *= 0.90;
    res.state = AvoidanceState::Clear;
    return res;
  }

  // Evaluate candidate heading directions along a rover-width corridor.
  const double max_eval_angle = 1.28;  // ~73 deg
  const double angle_step = 0.05;      // ~2.9 deg
  const double desired = std::clamp(desired_heading_error, -1.2, 1.2);
  const double min_forward_progress = config_.stop_distance + 0.10;

  double best_score = -1e9;
  double best_angle = 0.0;
  double best_clearance = 0.0;
  double best_side_clearance = 0.0;

  for (double theta = -max_eval_angle; theta <= max_eval_angle + 1e-6; theta += angle_step) {
    const double ct = std::cos(theta);
    const double st = std::sin(theta);

    double corridor_dist = std::min(range_max, 2.8);
    double min_lateral_margin = 1.5;

    for (const auto& pt : front_points) {
      // Rotate obstacle point into candidate heading frame.
      const double along = pt.x * ct + pt.y * st;
      const double across = -pt.x * st + pt.y * ct;
      if (along < 0.02) {
        continue;
      }
      if (std::abs(across) < inflated_r) {
        const double longitudinal_hit =
            along - std::sqrt(std::max(0.0, inflated_r * inflated_r - across * across));
        corridor_dist = std::min(corridor_dist, std::max(0.0, longitudinal_hit));
      } else if (along < 1.50) {
        min_lateral_margin = std::min(min_lateral_margin, std::abs(across) - inflated_r);
      }
    }

    const double forward_progress = corridor_dist * std::cos(normalizeAngle(theta - desired));
    if (corridor_dist < config_.stop_distance || forward_progress < min_forward_progress) {
      continue;
    }

    const double heading_penalty = std::abs(normalizeAngle(theta - desired));
    const double consistency_bonus =
        (std::abs(last_avoid_sign_) > 0.2 && (theta * last_avoid_sign_ > 0.0)) ? 0.26 : 0.0;
    const double center_bias = -0.10 * std::abs(theta);

    const double score =
        1.65 * std::min(corridor_dist, 2.4) +
        0.45 * std::min(min_lateral_margin, 0.70) -
        0.95 * heading_penalty +
        consistency_bonus +
        center_bias;

    if (score > best_score) {
      best_score = score;
      best_angle = theta;
      best_clearance = corridor_dist;
      best_side_clearance = min_lateral_margin;
    }
  }

  // No safe corridor available -> corridor is blocked.
  if (best_score < -1e8 || best_clearance < config_.stop_distance + 0.04) {
    res.state = AvoidanceState::Blocked;
    res.command = Twist2D{0.0, 0.0};
    return res;
  }

  res.state = AvoidanceState::Avoiding;
  res.selected_steering_angle = best_angle;
  if (std::abs(best_angle) > 0.10) {
    last_avoid_sign_ = (best_angle > 0.0) ? 1.0 : -1.0;
  }

  const double clearance_factor =
      std::clamp((best_clearance - config_.stop_distance) / 0.85, 0.35, 1.0);
  const double side_factor = std::clamp(0.55 + best_side_clearance, 0.65, 1.0);
  const double turn_slowdown = 1.0 / (1.0 + 0.95 * std::abs(best_angle));

  double speed = std::min(nominal_cmd.linear, config_.avoid_speed) *
                 clearance_factor * side_factor * turn_slowdown;
  if (std::abs(best_angle) > 1.05) {
    speed = std::min(speed, 0.14);
  }
  speed = std::clamp(speed, 0.12, config_.avoid_speed);

  res.command.linear = speed;
  res.command.angular =
      std::clamp(2.15 * best_angle, -config_.max_angular_vel, config_.max_angular_vel);
  return res;
}

}  // namespace agri_rover
