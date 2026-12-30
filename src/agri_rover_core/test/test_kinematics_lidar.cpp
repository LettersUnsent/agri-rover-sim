#include "agri_rover_core/diff_drive_model.hpp"
#include "agri_rover_core/greenhouse_world.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace agri_rover {
namespace {

TEST(DiffDriveModelTest, StraightMotionAndAccelerationLimit) {
  DiffDriveLimits limits;
  limits.max_linear_vel = 1.0;
  limits.max_linear_accel = 2.0;
  DiffDriveModel model(limits);
  model.reset(Pose2D{1.0, 2.0, 0.0});

  // First step should be acceleration-limited to 2.0 * 0.1 = 0.2 m/s
  model.step(Twist2D{1.0, 0.0}, 0.1);
  EXPECT_NEAR(model.velocity().linear, 0.2, 1e-6);
  EXPECT_NEAR(model.pose().x, 1.02, 1e-6);
  EXPECT_NEAR(model.pose().y, 2.0, 1e-6);

  // Reach steady speed and travel forward
  for (int i = 0; i < 20; ++i) {
    model.step(Twist2D{1.0, 0.0}, 0.1);
  }
  EXPECT_NEAR(model.velocity().linear, 1.0, 1e-6);
  EXPECT_GT(model.pose().x, 2.5);
  EXPECT_NEAR(model.pose().y, 2.0, 1e-6);
}

TEST(DiffDriveModelTest, ExactArcRotationPreservesRadius) {
  DiffDriveLimits limits;
  limits.max_linear_accel = 100.0;
  limits.max_angular_accel = 100.0;
  DiffDriveModel model(limits);
  model.reset(Pose2D{0.0, 0.0, 0.0});

  // Quarter circle of radius R = v / w = 1.0 m
  const double v = 0.5;
  const double w = 0.5;
  const int steps = 50;
  const double dt = (M_PI / 2.0) / (w * steps);
  for (int i = 0; i < steps; ++i) {
    model.step(Twist2D{v, w}, dt);
  }

  EXPECT_NEAR(model.pose().x, 1.0, 1e-4);
  EXPECT_NEAR(model.pose().y, 1.0, 1e-4);
  EXPECT_NEAR(model.pose().yaw, M_PI / 2.0, 1e-4);
}

TEST(GreenhouseWorldTest, LayoutAndPlantScanning) {
  GreenhouseWorld world;
  EXPECT_EQ(world.cropBeds().size(), 3u);
  EXPECT_EQ(world.aisleCentersY().size(), 4u);
  EXPECT_EQ(world.plants().size(), 48u);

  const auto& first_plant = world.plants().front();
  auto scanned = world.scanNearbyPlants(Pose2D{first_plant.x, first_plant.y - 0.8, 0.0});
  EXPECT_FALSE(scanned.empty());
  EXPECT_TRUE(world.plants().front().scanned);

  // Scanning again from the same pose should not report already-scanned plants.
  auto rescan = world.scanNearbyPlants(Pose2D{first_plant.x, first_plant.y - 0.8, 0.0});
  EXPECT_TRUE(rescan.empty());
}

TEST(GreenhouseWorldTest, RayTracedLidarDetectsDynamicObstacle) {
  GreenhouseWorld world;
  LidarConfig lidar;
  lidar.num_beams = 181;
  lidar.angle_min = -M_PI;
  lidar.angle_max = M_PI;
  lidar.range_max = 6.5;
  lidar.mount_x_offset = 0.0;

  const auto aisles = world.aisleCentersY();
  const Pose2D pose{4.0, aisles[0], 0.0};

  const auto scan_clear = world.computeLaserScan(pose, lidar, false);
  const size_t forward_idx = 90;  // angle = 0 rad
  EXPECT_NEAR(scan_clear[forward_idx], 6.5f, 1e-3f);

  const uint32_t obs_id = world.addObstacle(6.0, aisles[0], 0.30);
  EXPECT_GT(obs_id, 0u);

  const auto scan_blocked = world.computeLaserScan(pose, lidar, false);
  // Distance from x=4.0 to circle centered at x=6.0 with radius 0.30 is 1.70 m
  EXPECT_NEAR(scan_blocked[forward_idx], 1.70f, 1e-2f);

  const auto removed = world.removeNearestObstacle(6.05, aisles[0]);
  ASSERT_TRUE(removed.has_value());
  EXPECT_EQ(*removed, obs_id);
}

TEST(GreenhouseWorldTest, CollisionResolutionPushesRoverOutOfObstacle) {
  GreenhouseWorld world;
  const auto aisles = world.aisleCentersY();
  world.addObstacle(6.0, aisles[0], 0.30);

  Pose2D overlapping{5.8, aisles[0], 0.0};
  EXPECT_TRUE(world.collides(overlapping.x, overlapping.y, 0.26));
  EXPECT_TRUE(world.resolveCollision(overlapping, 0.26));
  EXPECT_FALSE(world.collides(overlapping.x, overlapping.y, 0.26));
}

}  // namespace
}  // namespace agri_rover
