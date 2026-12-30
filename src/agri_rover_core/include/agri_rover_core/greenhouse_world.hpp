#pragma once

#include "agri_rover_core/diff_drive_model.hpp"

#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace agri_rover {

struct Rect2D {
  double x_min{0.0};
  double y_min{0.0};
  double x_max{0.0};
  double y_max{0.0};
};

enum class ObstacleType : uint8_t {
  Crate = 0,
  Worker = 1,
  Puddle = 2,
};

struct DynamicObstacle {
  uint32_t id{0};
  ObstacleType type{ObstacleType::Crate};
  double x{0.0};
  double y{0.0};
  double radius{0.28};
  double vx{0.0};
  double vy{0.0};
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
  uint8_t side_index{0};  // 0 = lower edge of bed, 1 = upper edge of bed
  uint8_t slot_index{0};  // 0 .. plants_per_side - 1
  double x{0.0};
  double y{0.0};
  CropStatus true_status{CropStatus::Healthy};
  CropStatus observed_status{CropStatus::Unscanned};
  float health_score{0.95f};
  float moisture_pct{65.0f};
  float temperature_c{23.5f};
  float dry_rate_factor{1.0f};
  double spread_timer{0.0};
  bool scanned{false};
  bool being_treated{false};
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
  double plant_sensor_range{1.75};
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

  void resetPlants(uint32_t seed, bool reveal_initial_anomalies = false);
  void resetObservations();
  void resetEcologyCounters();

  // Dynamic obstacle management (static crates, patrolling workers, slippery puddles).
  uint32_t addObstacle(double x, double y, double radius = 0.28,
                       ObstacleType type = ObstacleType::Crate);
  std::optional<uint32_t> removeNearestObstacle(double x, double y, double max_pick_dist = 0.95);
  void clearObstacles();
  void stepDynamicObstacles(double dt, const Pose2D& rover_pose);

  // Ecology, disease spread, heatwave, and treatment simulation.
  void stepEcology(double dt, bool ecology_enabled = true);
  void triggerHeatwave(double duration_sec = 15.0);
  int triggerOutbreak(int count = 2);
  std::optional<uint32_t> infectNearestPlant(double x, double y, double max_dist = 1.8);
  bool treatPlant(uint32_t plant_id);
  std::optional<uint32_t> treatNearestAbnormalPlant(const Pose2D& rover_pose, double max_range = 1.95);
  void setPlantBeingTreated(int32_t plant_id);

  // 90-second greenhouse defense challenge mode.
  void startChallenge();
  void stopChallenge();
  bool stepChallenge(double dt, const Pose2D& rover_pose);

  // Collision & environment queries.
  bool collides(double x, double y, double radius, bool include_workers = true) const;
  bool resolveCollision(Pose2D& pose, double radius) const;
  bool isOnPuddle(const Pose2D& pose) const;
  bool isAtDock(const Pose2D& pose) const;
  Pose2D dockPose() const;
  Pose2D startPose() const;
  Pose2D servicePoseForPlant(const CropPlant& plant) const;

  // 2D ray-traced LiDAR (puddles are flat on floor and do not block laser rays).
  std::vector<float> computeLaserScan(const Pose2D& rover_pose, const LidarConfig& lidar,
                                      bool add_noise = true);

  // Scans nearby plants and returns newly observed indices.
  std::vector<size_t> scanNearbyPlants(const Pose2D& rover_pose);

  std::vector<double> aisleCentersY() const;
  float greenhouseHealthPct() const;
  std::string computeChallengeGrade() const;

  const GreenhouseConfig& config() const { return config_; }
  const std::vector<Rect2D>& cropBeds() const { return beds_; }
  const std::vector<CropPlant>& plants() const { return plants_; }
  const std::vector<DynamicObstacle>& obstacles() const { return obstacles_; }

  uint32_t treatedPlantsCount() const { return treated_plants_; }
  uint32_t spreadEventsCount() const { return spread_events_; }
  bool heatwaveActive() const { return heatwave_remaining_sec_ > 0.0; }
  float heatwaveRemainingSec() const { return static_cast<float>(heatwave_remaining_sec_); }
  bool challengeActive() const { return challenge_active_; }
  bool challengeFinished() const { return challenge_finished_; }
  float challengeRemainingSec() const { return static_cast<float>(challenge_remaining_sec_); }
  const std::string& challengeGrade() const { return challenge_grade_; }
  int32_t activeTreatmentPlantId() const { return active_treatment_plant_id_; }

private:
  double castRay(double ox, double oy, double dx, double dy, double max_range) const;
  bool infectPlantByIndex(size_t idx);

  GreenhouseConfig config_;
  std::vector<Rect2D> beds_;
  std::vector<CropPlant> plants_;
  std::vector<DynamicObstacle> obstacles_;
  uint32_t next_obstacle_id_{1};
  std::mt19937 rng_;

  uint32_t treated_plants_{0};
  uint32_t spread_events_{0};
  double heatwave_remaining_sec_{0.0};
  int32_t active_treatment_plant_id_{-1};

  bool challenge_active_{false};
  bool challenge_finished_{false};
  double challenge_elapsed_sec_{0.0};
  double challenge_remaining_sec_{90.0};
  uint8_t challenge_stage_{0};
  std::string challenge_grade_;
};

}  // namespace agri_rover
