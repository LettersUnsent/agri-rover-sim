#include "agri_rover_core/diff_drive_model.hpp"
#include "agri_rover_core/greenhouse_world.hpp"
#include "agri_rover_core/grid_astar.hpp"
#include "agri_rover_core/obstacle_avoidance.hpp"
#include "agri_rover_core/pure_pursuit.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <set>

namespace agri_rover {
namespace {

TEST(PlannerTest, FullSerpentinePathCoversAllAislesWithoutBedCollision) {
  GreenhouseWorld world;
  const auto path = generateInspectionPath(world, 0);
  ASSERT_GT(path.size(), 100u);

  std::set<uint8_t> covered_aisles;
  for (const auto& wp : path) {
    covered_aisles.insert(wp.aisle_index);
    EXPECT_FALSE(world.collides(wp.x, wp.y, world.config().rover_radius))
        << "Waypoint collides at (" << wp.x << ", " << wp.y << ")";
  }
  EXPECT_EQ(covered_aisles.size(), 4u);
}

TEST(PlannerTest, GridAStarPlansCollisionFreeShortcutAcrossBeds) {
  GreenhouseWorld world;
  const auto aisles = world.aisleCentersY();
  // Place a static crate in aisle 2 to force A* to route around beds and crates.
  world.addObstacle(8.0, aisles[1], 0.30, ObstacleType::Crate);

  GridAStarPlanner planner;
  const Pose2D start{11.5, aisles[0], 0.0};
  const Pose2D goal = world.servicePoseForPlant(world.plants()[42]);  // Bed 3 plant

  const auto path = planner.plan(world, start, goal);
  ASSERT_GT(path.size(), 15u);

  for (const auto& wp : path) {
    EXPECT_FALSE(world.collides(wp.x, wp.y, world.config().rover_radius, false))
        << "A* waypoint collides at (" << wp.x << ", " << wp.y << ")";
  }
  EXPECT_NEAR(path.back().x, goal.x, 0.30);
  EXPECT_NEAR(path.back().y, goal.y, 0.30);
}

TEST(AvoidanceTest, DetoursAroundSingleObstacleAndReachesGoal) {
  GreenhouseWorld world;
  const auto aisles = world.aisleCentersY();
  const double y = aisles[0];

  world.addObstacle(7.5, y + 0.05, 0.28, ObstacleType::Crate);

  DiffDriveModel model;
  model.reset(Pose2D{2.0, y, 0.0});

  PurePursuitTracker tracker;
  std::vector<Waypoint2D> path;
  for (double x = 2.0; x <= 12.0; x += 0.16) {
    path.push_back(Waypoint2D{x, y, 1});
  }
  tracker.setPath(path);

  LocalObstacleAvoider avoider;
  LidarConfig lidar;
  lidar.num_beams = 180;

  bool avoided = false;
  bool reached = false;
  for (int step = 0; step < 600; ++step) {
    const auto pursuit = tracker.compute(model.pose(), model.velocity().linear);
    if (pursuit.reached_goal) {
      reached = true;
      break;
    }
    const auto scan = world.computeLaserScan(model.pose(), lidar, false);
    const double inc = (lidar.angle_max - lidar.angle_min) / static_cast<double>(lidar.num_beams - 1);
    const auto res = avoider.evaluate(
        pursuit.command, pursuit.target_heading_error,
        scan, lidar.angle_min, inc, lidar.range_max);
    if (res.state == AvoidanceState::Avoiding) {
      avoided = true;
    }
    model.step(res.command, 0.05);
    EXPECT_FALSE(world.collides(model.pose().x, model.pose().y, world.config().rover_radius))
        << "Collision at step " << step << " pose=(" << model.pose().x << ", " << model.pose().y << ")";
  }

  EXPECT_TRUE(avoided);
  EXPECT_TRUE(reached);
}

TEST(AvoidanceTest, StopsSafelyWhenAisleIsCompletelyBlocked) {
  GreenhouseWorld world;
  const auto aisles = world.aisleCentersY();
  const double y = aisles[0];

  world.addObstacle(5.3, y - 0.62, 0.34, ObstacleType::Crate);
  world.addObstacle(5.3, y, 0.34, ObstacleType::Crate);
  world.addObstacle(5.3, y + 0.62, 0.34, ObstacleType::Crate);

  LidarConfig lidar;
  lidar.num_beams = 180;
  const Pose2D rover_pose{4.6, y, 0.0};
  const auto scan = world.computeLaserScan(rover_pose, lidar, false);
  const double inc = (lidar.angle_max - lidar.angle_min) / static_cast<double>(lidar.num_beams - 1);

  LocalObstacleAvoider avoider;
  const auto res = avoider.evaluate(
      Twist2D{0.75, 0.0}, 0.0, scan, lidar.angle_min, inc, lidar.range_max);

  EXPECT_EQ(res.state, AvoidanceState::Blocked);
  EXPECT_DOUBLE_EQ(res.command.linear, 0.0);
  EXPECT_DOUBLE_EQ(res.command.angular, 0.0);
}

}  // namespace
}  // namespace agri_rover
