#pragma once

#include "agri_rover_core/diff_drive_model.hpp"
#include "agri_rover_core/greenhouse_world.hpp"

#include <cstdint>
#include <vector>

namespace agri_rover {

struct Waypoint2D {
  double x{0.0};
  double y{0.0};
  uint8_t aisle_index{1};
};

struct PurePursuitConfig {
  double cruise_speed{0.78};
  double min_speed{0.24};
  double lookahead_min{0.58};
  double lookahead_max{1.15};
  double lookahead_gain{0.65};
  double goal_tolerance{0.22};
  double max_angular_vel{1.65};
};

struct PursuitOutput {
  Twist2D command;
  double target_heading_error{0.0};
  double progress_ratio{0.0};
  uint8_t active_aisle{1};
  bool reached_goal{false};
};

// Generates a smooth serpentine path covering all aisles (target_aisle == 0)
// or a single aisle (target_aisle in 1..N) from the given start pose.
std::vector<Waypoint2D> generateInspectionPath(const GreenhouseWorld& world,
                                               uint8_t target_aisle = 0,
                                               const Pose2D* current_pose = nullptr,
                                               double sample_step = 0.16);

class PurePursuitTracker {
public:
  explicit PurePursuitTracker(const PurePursuitConfig& config = PurePursuitConfig{});

  void setPath(std::vector<Waypoint2D> path);
  void resetProgress();
  bool hasPath() const { return !path_.empty(); }
  const std::vector<Waypoint2D>& path() const { return path_; }

  PursuitOutput compute(const Pose2D& pose, double current_speed);

private:
  PurePursuitConfig config_;
  std::vector<Waypoint2D> path_;
  size_t nearest_idx_{0};
};

}  // namespace agri_rover
