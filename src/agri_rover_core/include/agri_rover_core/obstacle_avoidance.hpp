#pragma once

#include "agri_rover_core/diff_drive_model.hpp"

#include <vector>

namespace agri_rover {

struct AvoidanceConfig {
  double rover_radius{0.26};
  double safety_margin{0.06};
  double lidar_mount_x{0.12};
  double trigger_distance{1.55};
  double stop_distance{0.24};
  double avoid_speed{0.52};
  double max_angular_vel{1.80};
};

enum class AvoidanceState {
  Clear,
  Avoiding,
  Blocked,
};

struct AvoidanceResult {
  Twist2D command;
  AvoidanceState state{AvoidanceState::Clear};
  double min_front_distance{99.0};
  double selected_steering_angle{0.0};
};

// Local 2D corridor obstacle avoidance operating purely on LaserScan ranges.
class LocalObstacleAvoider {
public:
  explicit LocalObstacleAvoider(const AvoidanceConfig& config = AvoidanceConfig{});

  void reset();

  AvoidanceResult evaluate(const Twist2D& nominal_cmd,
                           double desired_heading_error,
                           const std::vector<float>& scan_ranges,
                           double angle_min,
                           double angle_increment,
                           double range_max);

private:
  AvoidanceConfig config_;
  double last_avoid_sign_{0.0};
};

}  // namespace agri_rover
