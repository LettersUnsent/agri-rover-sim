#pragma once

#include "agri_rover_core/greenhouse_world.hpp"
#include "agri_rover_core/pure_pursuit.hpp"

#include <vector>

namespace agri_rover {

struct AStarConfig {
  double resolution{0.25};
  double inflation_margin{0.08};
  double sample_step{0.16};
};

// 2D occupancy-grid A* path planner with corner-cutting prevention and line-of-sight smoothing.
class GridAStarPlanner {
public:
  explicit GridAStarPlanner(const AStarConfig& config = AStarConfig{});

  std::vector<Waypoint2D> plan(const GreenhouseWorld& world,
                               const Pose2D& start,
                               const Pose2D& goal) const;

private:
  AStarConfig config_;
};

}  // namespace agri_rover
