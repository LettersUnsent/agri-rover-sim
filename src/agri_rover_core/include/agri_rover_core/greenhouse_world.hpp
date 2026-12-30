#pragma once

#include "agri_rover_core/diff_drive_model.hpp"

#include <cstdint>
#include <optional>
#include <random>
#include <vector>

namespace agri_rover {

struct Rect2D {
  double x_min{0.0};
  double y_min{0.0};
  double x_max{0.0};
  double y_max{0.0};
};

struct DynamicObstacle {
  uint32_t id{0};
  double x{0.0};
  double y{0.0};
  double radius{0.28};
};

enum class CropStatus : uint8_t {
  Unscanned = 0,
  Healthy = 1,
  Dry = 2,
  Diseased = 3,
};

struct CropPlant {
  uint32_t id{0};
  uint8_t row_index{0};
  double x{0.0};
  double y{0.0};
  CropStatus true_status{CropStatus::Healthy};
  CropStatus observed_status{CropStatus::Unscanned};
  float health_score{0.95f};
  float moisture_pct{65.0f};
  float temperature_c{23.5f};
  bool scanned{false};
};

struct GreenhouseConfig {
  double width{16.0};
  double height{10.8};
  double bed_x_min{2.8};
  double bed_x_max{13.2};
  double bed_width{0.80};
  double aisle_width{2.10};
  uint8_t num_beds{3};
  uint8_t plants_per_side{8};
  double rover_radius{0.26};
  double plant_sensor_range{1.65};
  uint32_t random_seed{42};
};

struct LidarConfig {
  int num_beams{180};
  double angle_min{-M_PI};
  double angle_max{M_PI};
  double range_min{0.12};
  double range_max{6.50};
  double noise_stddev{0.012};
  double mount_x_offset{0.12};
};

class GreenhouseWorld {
public:
  explicit GreenhouseWorld(const GreenhouseConfig& config = GreenhouseConfig{});

  void resetPlants(uint32_t seed);
  void resetObservations();

  // Manages dynamic circular obstacles placed in aisles.
  uint32_t addObstacle(double x, double y, double radius = 0.28);
  std::optional<uint32_t> removeNearestObstacle(double x, double y, double max_pick_dist = 0.90);
  void clearObstacles();

  // Returns true if a circle centered at (x, y) collides with walls, beds, or dynamic obstacles.
  bool collides(double x, double y, double radius) const;

  // Resolves rover penetration against walls, beds, and obstacles. Returns true if adjusted.
  bool resolveCollision(Pose2D& pose, double radius) const;

  // Computes a 2D ray-traced laser scan from the rover pose.
  std::vector<float> computeLaserScan(const Pose2D& rover_pose, const LidarConfig& lidar,
                                      bool add_noise = true);

  // Marks plants within sensor range as observed and returns indices of newly scanned plants.
  std::vector<size_t> scanNearbyPlants(const Pose2D& rover_pose);

  // Returns Y center coordinates of all inspection aisles (0 .. num_beds).
  std::vector<double> aisleCentersY() const;
  Pose2D startPose() const;

  const GreenhouseConfig& config() const { return config_; }
  const std::vector<Rect2D>& cropBeds() const { return beds_; }
  const std::vector<CropPlant>& plants() const { return plants_; }
  const std::vector<DynamicObstacle>& obstacles() const { return obstacles_; }

private:
  double castRay(double ox, double oy, double dx, double dy, double max_range) const;

  GreenhouseConfig config_;
  std::vector<Rect2D> beds_;
  std::vector<CropPlant> plants_;
  std::vector<DynamicObstacle> obstacles_;
  uint32_t next_obstacle_id_{1};
  std::mt19937 rng_;
};

}  // namespace agri_rover
