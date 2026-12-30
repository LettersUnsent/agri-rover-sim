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
  resetPlants(config_.random_seed);
}

void GreenhouseWorld::resetPlants(uint32_t seed) {
  plants_.clear();
  std::mt19937 gen(seed);
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  std::uniform_real_distribution<float> temp_jitter(-0.8f, 1.2f);

  const double bed_len = config_.bed_x_max - config_.bed_x_min;
  const double spacing = bed_len / static_cast<double>(config_.plants_per_side);
  const double edge_inset = 0.18;

  uint32_t id = 1;
  for (uint8_t b = 0; b < beds_.size(); ++b) {
    const auto& bed = beds_[b];
    const double ys[2] = {bed.y_min + edge_inset, bed.y_max - edge_inset};
    for (double py : ys) {
      for (uint8_t j = 0; j < config_.plants_per_side; ++j) {
        CropPlant p;
        p.id = id++;
        p.row_index = static_cast<uint8_t>(b + 1);
        p.x = bed.x_min + (static_cast<double>(j) + 0.5) * spacing;
        p.y = py;
        p.observed_status = CropStatus::Unscanned;
        p.scanned = false;

        const double roll = u01(gen);
        if (roll < 0.085) {
          p.true_status = CropStatus::Diseased;
          p.health_score = static_cast<float>(0.34 + 0.18 * u01(gen));
          p.moisture_pct = static_cast<float>(48.0 + 14.0 * u01(gen));
          p.temperature_c = 25.4f + temp_jitter(gen);
        } else if (roll < 0.21) {
          p.true_status = CropStatus::Dry;
          p.health_score = static_cast<float>(0.62 + 0.14 * u01(gen));
          p.moisture_pct = static_cast<float>(24.0 + 11.0 * u01(gen));
          p.temperature_c = 24.6f + temp_jitter(gen);
        } else {
          p.true_status = CropStatus::Healthy;
          p.health_score = static_cast<float>(0.86 + 0.13 * u01(gen));
          p.moisture_pct = static_cast<float>(58.0 + 16.0 * u01(gen));
          p.temperature_c = 23.0f + temp_jitter(gen);
        }
        plants_.push_back(p);
      }
    }
  }
}

void GreenhouseWorld::resetObservations() {
  for (auto& p : plants_) {
    p.scanned = false;
    p.observed_status = CropStatus::Unscanned;
  }
}

uint32_t GreenhouseWorld::addObstacle(double x, double y, double radius) {
  const double clamped_r = std::clamp(radius, 0.16, 0.55);
  const double cx = std::clamp(x, clamped_r + 0.05, config_.width - clamped_r - 0.05);
  const double cy = std::clamp(y, clamped_r + 0.05, config_.height - clamped_r - 0.05);

  DynamicObstacle obs;
  obs.id = next_obstacle_id_++;
  obs.x = cx;
  obs.y = cy;
  obs.radius = clamped_r;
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
    const double d = std::hypot(obstacles_[i].x - x, obstacles_[i].y - y);
    if (d <= best_dist) {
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

bool GreenhouseWorld::collides(double x, double y, double radius) const {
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

Pose2D GreenhouseWorld::startPose() const {
  const auto centers = aisleCentersY();
  return Pose2D{1.45, centers.front(), 0.0};
}

}  // namespace agri_rover
