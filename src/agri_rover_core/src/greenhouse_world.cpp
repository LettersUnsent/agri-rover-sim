#include "agri_rover_core/greenhouse_world.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace agri_rover {

namespace {

double raySegmentIntersect(double ox, double oy, double dx, double dy,
                           double ax, double ay, double bx, double by) {
  const double sx = bx - ax;
  const double sy = by - ay;
  const double denom = dx * sy - dy * sx;
  if (std::abs(denom) < 1e-9) {
    return std::numeric_limits<double>::infinity();
  }
  const double qpx = ax - ox;
  const double qpy = ay - oy;
  const double t = (qpx * sy - qpy * sx) / denom;
  const double u = (qpx * dy - qpy * dx) / denom;
  if (t >= 0.0 && u >= 0.0 && u <= 1.0) {
    return t;
  }
  return std::numeric_limits<double>::infinity();
}

double rayRectIntersect(double ox, double oy, double dx, double dy, const Rect2D& r) {
  double t_min = 0.0;
  double t_max = std::numeric_limits<double>::infinity();

  if (std::abs(dx) < 1e-9) {
    if (ox < r.x_min || ox > r.x_max) {
      return std::numeric_limits<double>::infinity();
    }
  } else {
    double tx1 = (r.x_min - ox) / dx;
    double tx2 = (r.x_max - ox) / dx;
    if (tx1 > tx2) std::swap(tx1, tx2);
    t_min = std::max(t_min, tx1);
    t_max = std::min(t_max, tx2);
  }

  if (std::abs(dy) < 1e-9) {
    if (oy < r.y_min || oy > r.y_max) {
      return std::numeric_limits<double>::infinity();
    }
  } else {
    double ty1 = (r.y_min - oy) / dy;
    double ty2 = (r.y_max - oy) / dy;
    if (ty1 > ty2) std::swap(ty1, ty2);
    t_min = std::max(t_min, ty1);
    t_max = std::min(t_max, ty2);
  }

  if (t_max >= t_min && t_max >= 0.0) {
    return t_min >= 0.0 ? t_min : t_max;
  }
  return std::numeric_limits<double>::infinity();
}

double rayCircleIntersect(double ox, double oy, double dx, double dy,
                          double cx, double cy, double radius) {
  const double fx = ox - cx;
  const double fy = oy - cy;
  const double b = 2.0 * (fx * dx + fy * dy);
  const double c = fx * fx + fy * fy - radius * radius;
  const double disc = b * b - 4.0 * c;
  if (disc < 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  const double sqrt_disc = std::sqrt(disc);
  const double t1 = (-b - sqrt_disc) * 0.5;
  if (t1 >= 0.0) {
    return t1;
  }
  const double t2 = (-b + sqrt_disc) * 0.5;
  if (t2 >= 0.0) {
    return t2;
  }
  return std::numeric_limits<double>::infinity();
}

bool circleRectIntersects(double cx, double cy, double radius, const Rect2D& r) {
  const double closest_x = std::clamp(cx, r.x_min, r.x_max);
  const double closest_y = std::clamp(cy, r.y_min, r.y_max);
  const double dx = cx - closest_x;
  const double dy = cy - closest_y;
  return (dx * dx + dy * dy) < (radius * radius);
}

}  // namespace

GreenhouseWorld::GreenhouseWorld(const GreenhouseConfig& config)
    : config_(config), rng_(config.random_seed) {
  beds_.clear();
  for (uint8_t i = 0; i < config_.num_beds; ++i) {
    const double y_min = config_.aisle_width + i * (config_.bed_width + config_.aisle_width);
    const double y_max = y_min + config_.bed_width;
    beds_.push_back(Rect2D{config_.bed_x_min, y_min, config_.bed_x_max, y_max});
  }
  resetPlants(config_.random_seed, false);
}

void GreenhouseWorld::resetPlants(uint32_t seed, bool reveal_initial_anomalies) {
  plants_.clear();
  std::mt19937 gen(seed);
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  std::uniform_real_distribution<float> temp_jitter(-0.7f, 1.0f);
  std::uniform_real_distribution<float> dry_factor(0.75f, 1.30f);

  const double bed_len = config_.bed_x_max - config_.bed_x_min;
  const double spacing = bed_len / static_cast<double>(config_.plants_per_side);
  const double edge_inset = 0.18;

  uint32_t id = 1;
  for (uint8_t b = 0; b < beds_.size(); ++b) {
    const auto& bed = beds_[b];
    const double ys[2] = {bed.y_min + edge_inset, bed.y_max - edge_inset};
    for (uint8_t s = 0; s < 2; ++s) {
      for (uint8_t j = 0; j < config_.plants_per_side; ++j) {
        CropPlant p;
        p.id = id++;
        p.row_index = static_cast<uint8_t>(b + 1);
        p.side_index = s;
        p.slot_index = j;
        p.x = bed.x_min + (static_cast<double>(j) + 0.5) * spacing;
        p.y = ys[s];
        p.dry_rate_factor = dry_factor(gen);
        p.spread_timer = 0.0;
        p.being_treated = false;

        const double roll = u01(gen);
        if (roll < 0.065) {
          p.true_status = CropStatus::Diseased;
          p.health_score = static_cast<float>(0.42 + 0.14 * u01(gen));
          p.moisture_pct = static_cast<float>(50.0 + 12.0 * u01(gen));
          p.temperature_c = 25.4f + temp_jitter(gen);
        } else if (roll < 0.18) {
          p.true_status = CropStatus::Dry;
          p.health_score = static_cast<float>(0.68 + 0.12 * u01(gen));
          p.moisture_pct = static_cast<float>(26.0 + 9.0 * u01(gen));
          p.temperature_c = 24.5f + temp_jitter(gen);
        } else {
          p.true_status = CropStatus::Healthy;
          p.health_score = static_cast<float>(0.89 + 0.10 * u01(gen));
          p.moisture_pct = static_cast<float>(56.0 + 20.0 * u01(gen));
          p.temperature_c = 23.0f + temp_jitter(gen);
        }

        if (reveal_initial_anomalies && p.true_status != CropStatus::Healthy) {
          p.scanned = true;
          p.observed_status = p.true_status;
        } else {
          p.scanned = false;
          p.observed_status = CropStatus::Unscanned;
        }
        plants_.push_back(p);
      }
    }
  }
  resetEcologyCounters();
}

void GreenhouseWorld::resetObservations() {
  for (auto& p : plants_) {
    p.scanned = false;
    p.observed_status = CropStatus::Unscanned;
    p.being_treated = false;
  }
}

void GreenhouseWorld::resetEcologyCounters() {
  treated_plants_ = 0;
  spread_events_ = 0;
  heatwave_remaining_sec_ = 0.0;
  active_treatment_plant_id_ = -1;
}

uint32_t GreenhouseWorld::addObstacle(double x, double y, double radius, ObstacleType type) {
  DynamicObstacle obs;
  obs.id = next_obstacle_id_++;
  obs.type = type;

  if (type == ObstacleType::Puddle) {
    const double r = std::clamp(radius > 0.1 ? radius : 0.62, 0.35, 0.95);
    obs.radius = r;
    obs.x = std::clamp(x, r + 0.1, config_.width - r - 0.1);
    obs.y = std::clamp(y, r + 0.1, config_.height - r - 0.1);
    obs.vx = 0.0;
    obs.vy = 0.0;
  } else if (type == ObstacleType::Worker) {
    const double r = std::clamp(radius > 0.1 ? radius : 0.25, 0.20, 0.34);
    obs.radius = r;
    const auto aisles = aisleCentersY();
    double best_y = aisles.empty() ? y : aisles.front();
    double best_d = 1e9;
    for (double ay : aisles) {
      if (std::abs(ay - y) < best_d) {
        best_d = std::abs(ay - y);
        best_y = ay;
      }
    }
    obs.x = std::clamp(x, 2.0, config_.width - 2.0);
    obs.y = best_y;
    obs.vx = (obs.x > config_.width * 0.5) ? -0.42 : 0.42;
    obs.vy = 0.0;
  } else {
    const double r = std::clamp(radius > 0.05 ? radius : 0.28, 0.16, 0.55);
    obs.radius = r;
    obs.x = std::clamp(x, r + 0.05, config_.width - r - 0.05);
    obs.y = std::clamp(y, r + 0.05, config_.height - r - 0.05);
    obs.vx = 0.0;
    obs.vy = 0.0;
  }

  obstacles_.push_back(obs);
  return obs.id;
}

std::optional<uint32_t> GreenhouseWorld::removeNearestObstacle(double x, double y, double max_pick_dist) {
  if (obstacles_.empty()) {
    return std::nullopt;
  }
  double best_dist = max_pick_dist;
  size_t best_idx = obstacles_.size();
  for (size_t i = 0; i < obstacles_.size(); ++i) {
    const double pick_bonus = (obstacles_[i].type == ObstacleType::Puddle) ? 0.35 : 0.0;
    const double d = std::hypot(obstacles_[i].x - x, obstacles_[i].y - y);
    if (d <= best_dist + pick_bonus) {
      best_dist = d;
      best_idx = i;
    }
  }
  if (best_idx == obstacles_.size()) {
    return std::nullopt;
  }
  const uint32_t removed_id = obstacles_[best_idx].id;
  obstacles_.erase(obstacles_.begin() + static_cast<std::ptrdiff_t>(best_idx));
  return removed_id;
}

void GreenhouseWorld::clearObstacles() {
  obstacles_.clear();
}

void GreenhouseWorld::stepDynamicObstacles(double dt, const Pose2D& rover_pose) {
  if (dt <= 0.0) {
    return;
  }
  for (size_t i = 0; i < obstacles_.size(); ++i) {
    auto& obs = obstacles_[i];
    if (obs.type != ObstacleType::Worker) {
      continue;
    }

    const double next_x = obs.x + obs.vx * dt;
    bool reverse = false;

    if (next_x < 1.90 || next_x > config_.width - 1.90) {
      reverse = true;
    }

    // Politely yield and reverse if walking directly into the rover.
    const double rover_dx = rover_pose.x - next_x;
    const double rover_dy = rover_pose.y - obs.y;
    if (std::hypot(rover_dx, rover_dy) < obs.radius + config_.rover_radius + 0.30 &&
        rover_dx * obs.vx > 0.0) {
      reverse = true;
    }

    // Reverse before hitting crates or another worker in the same aisle.
    for (size_t j = 0; j < obstacles_.size(); ++j) {
      if (i == j || obstacles_[j].type == ObstacleType::Puddle) {
        continue;
      }
      const double d = std::hypot(next_x - obstacles_[j].x, obs.y - obstacles_[j].y);
      if (d < obs.radius + obstacles_[j].radius + 0.16) {
        reverse = true;
        break;
      }
    }

    if (reverse) {
      obs.vx = -obs.vx;
    } else {
      obs.x = next_x;
    }
  }
}

void GreenhouseWorld::stepEcology(double dt, bool ecology_enabled) {
  if (!ecology_enabled || dt <= 0.0) {
    return;
  }

  const bool heat = heatwave_remaining_sec_ > 0.0;
  if (heat) {
    heatwave_remaining_sec_ = std::max(0.0, heatwave_remaining_sec_ - dt);
  }

  const double evap_base = heat ? 2.05 : (challenge_active_ ? 0.34 : 0.24);
  const double spread_period = heat ? 10.0 : (challenge_active_ ? 11.5 : 14.5);

  std::vector<size_t> to_infect;

  for (size_t i = 0; i < plants_.size(); ++i) {
    auto& p = plants_[i];
    if (p.being_treated) {
      continue;
    }

    // Gradual transpiration
    p.moisture_pct = std::max(12.0f, p.moisture_pct - static_cast<float>(evap_base * p.dry_rate_factor * dt));
    const float target_temp = heat ? 28.4f : (p.true_status == CropStatus::Diseased ? 25.8f : 23.2f);
    p.temperature_c += static_cast<float>((target_temp - p.temperature_c) * std::min(1.0, dt * 0.4));

    if (p.true_status == CropStatus::Healthy) {
      if (p.moisture_pct < 35.0f) {
        p.true_status = CropStatus::Dry;
        p.scanned = true;
        p.observed_status = CropStatus::Dry;
      }
    } else if (p.true_status == CropStatus::Dry) {
      p.health_score = std::max(0.32f, p.health_score - static_cast<float>(0.0055 * dt));
    } else if (p.true_status == CropStatus::Diseased) {
      p.health_score = std::max(0.18f, p.health_score - static_cast<float>(0.0085 * dt));
      if (p.scanned) {
        p.spread_timer += dt;
      }
      if (p.spread_timer >= spread_period) {
        p.spread_timer = 0.0;
        // Pick an adjacent healthy or dry neighbor on the same bed side
        std::vector<size_t> candidates;
        if (p.slot_index > 0 && i >= 1 &&
            plants_[i - 1].row_index == p.row_index &&
            plants_[i - 1].side_index == p.side_index &&
            plants_[i - 1].true_status != CropStatus::Diseased) {
          candidates.push_back(i - 1);
        }
        if (p.slot_index + 1 < config_.plants_per_side && i + 1 < plants_.size() &&
            plants_[i + 1].row_index == p.row_index &&
            plants_[i + 1].side_index == p.side_index &&
            plants_[i + 1].true_status != CropStatus::Diseased) {
          candidates.push_back(i + 1);
        }
        if (!candidates.empty()) {
          std::uniform_int_distribution<size_t> pick(0, candidates.size() - 1);
          to_infect.push_back(candidates[pick(rng_)]);
        }
      }
    }
  }

  for (size_t idx : to_infect) {
    if (infectPlantByIndex(idx)) {
      ++spread_events_;
    }
  }
}

bool GreenhouseWorld::infectPlantByIndex(size_t idx) {
  if (idx >= plants_.size()) {
    return false;
  }
  auto& p = plants_[idx];
  if (p.true_status == CropStatus::Diseased) {
    return false;
  }
  p.true_status = CropStatus::Diseased;
  p.scanned = true;
  p.observed_status = CropStatus::Diseased;
  p.health_score = std::min(p.health_score, 0.52f);
  p.temperature_c = std::max(p.temperature_c, 25.6f);
  p.spread_timer = 0.0;
  return true;
}

void GreenhouseWorld::triggerHeatwave(double duration_sec) {
  heatwave_remaining_sec_ = std::max(heatwave_remaining_sec_, duration_sec);
}

int GreenhouseWorld::triggerOutbreak(int count) {
  std::vector<size_t> healthy_indices;
  for (size_t i = 0; i < plants_.size(); ++i) {
    if (plants_[i].true_status != CropStatus::Diseased) {
      healthy_indices.push_back(i);
    }
  }
  std::shuffle(healthy_indices.begin(), healthy_indices.end(), rng_);
  int infected = 0;
  uint8_t last_row = 0;
  for (size_t idx : healthy_indices) {
    if (infected >= count) break;
    if (infected > 0 && plants_[idx].row_index == last_row && healthy_indices.size() > 6) {
      continue;
    }
    if (infectPlantByIndex(idx)) {
      last_row = plants_[idx].row_index;
      ++infected;
    }
  }
  return infected;
}

std::optional<uint32_t> GreenhouseWorld::infectNearestPlant(double x, double y, double max_dist) {
  double best_d = max_dist;
  size_t best_idx = plants_.size();
  for (size_t i = 0; i < plants_.size(); ++i) {
    const double d = std::hypot(plants_[i].x - x, plants_[i].y - y);
    if (d <= best_d) {
      best_d = d;
      best_idx = i;
    }
  }
  if (best_idx == plants_.size()) {
    return std::nullopt;
  }
  infectPlantByIndex(best_idx);
  return plants_[best_idx].id;
}

bool GreenhouseWorld::treatPlant(uint32_t plant_id) {
  for (auto& p : plants_) {
    if (p.id == plant_id) {
      const bool was_abnormal = (p.true_status != CropStatus::Healthy);
      p.true_status = CropStatus::Healthy;
      p.observed_status = CropStatus::Healthy;
      p.scanned = true;
      p.being_treated = false;
      p.health_score = 0.96f;
      p.moisture_pct = 76.0f;
      p.temperature_c = 23.1f;
      p.spread_timer = 0.0;
      if (was_abnormal) {
        ++treated_plants_;
      }
      if (active_treatment_plant_id_ == static_cast<int32_t>(plant_id)) {
        active_treatment_plant_id_ = -1;
      }
      return true;
    }
  }
  return false;
}

std::optional<uint32_t> GreenhouseWorld::treatNearestAbnormalPlant(const Pose2D& rover_pose,
                                                                   double max_range) {
  double best_d = max_range;
  uint32_t best_id = 0;
  for (const auto& p : plants_) {
    if (p.true_status == CropStatus::Healthy) {
      continue;
    }
    const double d = std::hypot(p.x - rover_pose.x, p.y - rover_pose.y);
    if (d <= best_d) {
      best_d = d;
      best_id = p.id;
    }
  }
  if (best_id == 0) {
    return std::nullopt;
  }
  treatPlant(best_id);
  return best_id;
}

void GreenhouseWorld::setPlantBeingTreated(int32_t plant_id) {
  active_treatment_plant_id_ = plant_id;
  for (auto& p : plants_) {
    p.being_treated = (static_cast<int32_t>(p.id) == plant_id);
  }
}

void GreenhouseWorld::startChallenge() {
  clearObstacles();
  // Start with a clean, balanced greenhouse and 3 initial anomalies for immediate action.
  resetPlants(config_.random_seed + 101, true);
  for (auto& p : plants_) {
    p.true_status = CropStatus::Healthy;
    p.observed_status = CropStatus::Healthy;
    p.scanned = true;
    p.health_score = 0.95f;
    p.moisture_pct = 62.0f;
  }
  // Seed 2 dry plants and 1 active disease point
  if (plants_.size() >= 40) {
    plants_[4].true_status = CropStatus::Dry;
    plants_[4].observed_status = CropStatus::Dry;
    plants_[4].moisture_pct = 29.0f;
    plants_[4].health_score = 0.72f;

    plants_[20].true_status = CropStatus::Dry;
    plants_[20].observed_status = CropStatus::Dry;
    plants_[20].moisture_pct = 30.0f;
    plants_[20].health_score = 0.74f;

    infectPlantByIndex(12);
  }

  resetEcologyCounters();
  challenge_active_ = true;
  challenge_finished_ = false;
  challenge_elapsed_sec_ = 0.0;
  challenge_remaining_sec_ = 90.0;
  challenge_stage_ = 0;
  challenge_grade_.clear();
}

void GreenhouseWorld::stopChallenge() {
  challenge_active_ = false;
  challenge_finished_ = false;
  challenge_remaining_sec_ = 90.0;
  challenge_grade_.clear();
}

bool GreenhouseWorld::stepChallenge(double dt, const Pose2D& rover_pose) {
  if (!challenge_active_ || dt <= 0.0) {
    return false;
  }
  challenge_elapsed_sec_ += dt;
  challenge_remaining_sec_ = std::max(0.0, 90.0 - challenge_elapsed_sec_);

  const auto aisles = aisleCentersY();

  // Scripted escalation waves during the 90-second greenhouse defense challenge
  if (challenge_stage_ == 0 && challenge_elapsed_sec_ >= 10.0) {
    challenge_stage_ = 1;
    if (aisles.size() >= 2) {
      addObstacle(12.2, aisles[1], 0.25, ObstacleType::Worker);
    }
  } else if (challenge_stage_ == 1 && challenge_elapsed_sec_ >= 22.0) {
    challenge_stage_ = 2;
    triggerOutbreak(2);
  } else if (challenge_stage_ == 2 && challenge_elapsed_sec_ >= 40.0) {
    challenge_stage_ = 3;
    triggerHeatwave(15.0);
  } else if (challenge_stage_ == 3 && challenge_elapsed_sec_ >= 58.0) {
    challenge_stage_ = 4;
    if (aisles.size() >= 3) {
      addObstacle(3.5, aisles[2], 0.25, ObstacleType::Worker);
      const double cx = (std::abs(rover_pose.x - 8.0) > 1.5) ? 8.0 : 5.2;
      addObstacle(cx, aisles[0] + 0.12, 0.28, ObstacleType::Crate);
    }
  } else if (challenge_stage_ == 4 && challenge_elapsed_sec_ >= 72.0) {
    challenge_stage_ = 5;
    triggerOutbreak(1);
  }

  if (challenge_remaining_sec_ <= 0.0) {
    challenge_active_ = false;
    challenge_finished_ = true;
    challenge_grade_ = computeChallengeGrade();
    return true;
  }
  return false;
}

bool GreenhouseWorld::collides(double x, double y, double radius, bool include_workers) const {
  if (x - radius < 0.0 || x + radius > config_.width ||
      y - radius < 0.0 || y + radius > config_.height) {
    return true;
  }
  for (const auto& bed : beds_) {
    if (circleRectIntersects(x, y, radius, bed)) {
      return true;
    }
  }
  for (const auto& obs : obstacles_) {
    if (obs.type == ObstacleType::Puddle) {
      continue;
    }
    if (!include_workers && obs.type == ObstacleType::Worker) {
      continue;
    }
    const double d = std::hypot(x - obs.x, y - obs.y);
    if (d < radius + obs.radius) {
      return true;
    }
  }
  return false;
}

bool GreenhouseWorld::resolveCollision(Pose2D& pose, double radius) const {
  bool adjusted = false;
  const double pad = 0.005;

  if (pose.x < radius + pad) {
    pose.x = radius + pad;
    adjusted = true;
  } else if (pose.x > config_.width - radius - pad) {
    pose.x = config_.width - radius - pad;
    adjusted = true;
  }
  if (pose.y < radius + pad) {
    pose.y = radius + pad;
    adjusted = true;
  } else if (pose.y > config_.height - radius - pad) {
    pose.y = config_.height - radius - pad;
    adjusted = true;
  }

  for (const auto& bed : beds_) {
    const double closest_x = std::clamp(pose.x, bed.x_min, bed.x_max);
    const double closest_y = std::clamp(pose.y, bed.y_min, bed.y_max);
    const double dx = pose.x - closest_x;
    const double dy = pose.y - closest_y;
    const double dist = std::hypot(dx, dy);
    if (dist < radius) {
      adjusted = true;
      if (dist > 1e-6) {
        const double push = (radius + pad - dist);
        pose.x += (dx / dist) * push;
        pose.y += (dy / dist) * push;
      } else {
        pose.y = (pose.y < 0.5 * (bed.y_min + bed.y_max)) ? (bed.y_min - radius - pad)
                                                          : (bed.y_max + radius + pad);
      }
    }
  }

  for (const auto& obs : obstacles_) {
    if (obs.type == ObstacleType::Puddle) {
      continue;
    }
    const double dx = pose.x - obs.x;
    const double dy = pose.y - obs.y;
    const double dist = std::hypot(dx, dy);
    const double min_d = radius + obs.radius;
    if (dist < min_d) {
      adjusted = true;
      const double nx = (dist > 1e-6) ? (dx / dist) : 1.0;
      const double ny = (dist > 1e-6) ? (dy / dist) : 0.0;
      const double push = (min_d + pad - dist);
      pose.x += nx * push;
      pose.y += ny * push;
    }
  }

  return adjusted;
}

bool GreenhouseWorld::isOnPuddle(const Pose2D& pose) const {
  for (const auto& obs : obstacles_) {
    if (obs.type != ObstacleType::Puddle) {
      continue;
    }
    if (std::hypot(pose.x - obs.x, pose.y - obs.y) <= obs.radius + 0.10) {
      return true;
    }
  }
  return false;
}

Pose2D GreenhouseWorld::dockPose() const {
  const auto centers = aisleCentersY();
  return Pose2D{0.92, centers.empty() ? 1.05 : centers.front(), 0.0};
}

bool GreenhouseWorld::isAtDock(const Pose2D& pose) const {
  const auto d = dockPose();
  return std::hypot(pose.x - d.x, pose.y - d.y) <= 0.62;
}

Pose2D GreenhouseWorld::startPose() const {
  const auto centers = aisleCentersY();
  return Pose2D{1.35, centers.empty() ? 1.05 : centers.front(), 0.0};
}

Pose2D GreenhouseWorld::servicePoseForPlant(const CropPlant& plant) const {
  const auto aisles = aisleCentersY();
  double best_y = plant.y;
  double best_d = 1e9;
  for (double ay : aisles) {
    const double d = std::abs(ay - plant.y);
    if (d < best_d) {
      best_d = d;
      best_y = ay;
    }
  }
  Pose2D candidate{plant.x, best_y, 0.0};
  if (!collides(candidate.x, candidate.y, config_.rover_radius + 0.06, false)) {
    return candidate;
  }
  // Try small lateral offsets along the aisle if a static crate sits right beside the plant.
  const double offsets[6] = {-0.65, 0.65, -0.38, 0.38, -1.05, 1.05};
  for (double dx : offsets) {
    const double cx = std::clamp(plant.x + dx, 1.2, config_.width - 1.2);
    if (!collides(cx, best_y, config_.rover_radius + 0.06, false)) {
      return Pose2D{cx, best_y, 0.0};
    }
  }
  return candidate;
}

double GreenhouseWorld::castRay(double ox, double oy, double dx, double dy, double max_range) const {
  double best = max_range;
  const double W = config_.width;
  const double H = config_.height;

  best = std::min(best, raySegmentIntersect(ox, oy, dx, dy, 0.0, 0.0, W, 0.0));
  best = std::min(best, raySegmentIntersect(ox, oy, dx, dy, W, 0.0, W, H));
  best = std::min(best, raySegmentIntersect(ox, oy, dx, dy, W, H, 0.0, H));
  best = std::min(best, raySegmentIntersect(ox, oy, dx, dy, 0.0, H, 0.0, 0.0));

  for (const auto& bed : beds_) {
    best = std::min(best, rayRectIntersect(ox, oy, dx, dy, bed));
  }
  for (const auto& obs : obstacles_) {
    if (obs.type == ObstacleType::Puddle) {
      continue;
    }
    best = std::min(best, rayCircleIntersect(ox, oy, dx, dy, obs.x, obs.y, obs.radius));
  }
  return best;
}

std::vector<float> GreenhouseWorld::computeLaserScan(const Pose2D& rover_pose,
                                                     const LidarConfig& lidar,
                                                     bool add_noise) {
  std::vector<float> ranges(static_cast<size_t>(lidar.num_beams), static_cast<float>(lidar.range_max));
  if (lidar.num_beams <= 1) {
    return ranges;
  }

  const double ox = rover_pose.x + lidar.mount_x_offset * std::cos(rover_pose.yaw);
  const double oy = rover_pose.y + lidar.mount_x_offset * std::sin(rover_pose.yaw);
  const double step = (lidar.angle_max - lidar.angle_min) / static_cast<double>(lidar.num_beams - 1);
  std::normal_distribution<double> noise_dist(0.0, lidar.noise_stddev);

  for (int i = 0; i < lidar.num_beams; ++i) {
    const double rel_angle = lidar.angle_min + static_cast<double>(i) * step;
    const double world_angle = rover_pose.yaw + rel_angle;
    const double dx = std::cos(world_angle);
    const double dy = std::sin(world_angle);

    double d = castRay(ox, oy, dx, dy, lidar.range_max);
    if (add_noise && d < lidar.range_max - 1e-3 && lidar.noise_stddev > 0.0) {
      d += noise_dist(rng_);
    }
    d = std::clamp(d, lidar.range_min, lidar.range_max);
    ranges[static_cast<size_t>(i)] = static_cast<float>(d);
  }
  return ranges;
}

std::vector<size_t> GreenhouseWorld::scanNearbyPlants(const Pose2D& rover_pose) {
  std::vector<size_t> newly_scanned;
  const double r2 = config_.plant_sensor_range * config_.plant_sensor_range;
  for (size_t i = 0; i < plants_.size(); ++i) {
    auto& p = plants_[i];
    if (p.scanned) {
      continue;
    }
    const double dx = p.x - rover_pose.x;
    const double dy = p.y - rover_pose.y;
    if (dx * dx + dy * dy <= r2) {
      p.scanned = true;
      p.observed_status = p.true_status;
      newly_scanned.push_back(i);
    }
  }
  return newly_scanned;
}

std::vector<double> GreenhouseWorld::aisleCentersY() const {
  std::vector<double> centers;
  centers.reserve(static_cast<size_t>(config_.num_beds) + 1);
  for (uint8_t i = 0; i <= config_.num_beds; ++i) {
    const double y = 0.5 * config_.aisle_width + i * (config_.aisle_width + config_.bed_width);
    centers.push_back(y);
  }
  return centers;
}

float GreenhouseWorld::greenhouseHealthPct() const {
  if (plants_.empty()) {
    return 100.0f;
  }
  double sum = 0.0;
  for (const auto& p : plants_) {
    sum += static_cast<double>(p.health_score);
  }
  return static_cast<float>(std::clamp((sum / static_cast<double>(plants_.size())) * 100.0, 0.0, 100.0));
}

std::string GreenhouseWorld::computeChallengeGrade() const {
  const float health = greenhouseHealthPct();
  if (health >= 88.0f && spread_events_ <= 2) {
    return "S";
  }
  if (health >= 78.0f) {
    return "A";
  }
  if (health >= 65.0f) {
    return "B";
  }
  return "C";
}

}  // namespace agri_rover
