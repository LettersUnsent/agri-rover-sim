#include "agri_rover_core/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>

namespace agri_rover {

namespace {

void appendLine(std::vector<Waypoint2D>& out, double x0, double y0, double x1, double y1,
                uint8_t aisle_index, double step) {
  const double dist = std::hypot(x1 - x0, y1 - y0);
  const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
  for (int i = (out.empty() ? 0 : 1); i <= n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    out.push_back(Waypoint2D{x0 + t * (x1 - x0), y0 + t * (y1 - y0), aisle_index});
  }
}

void appendSemicircleTurn(std::vector<Waypoint2D>& out, double cx, double y_from, double y_to,
                          bool bulge_right, uint8_t aisle_index, double step) {
  const double cy = 0.5 * (y_from + y_to);
  const double radius = 0.5 * std::abs(y_to - y_from);
  const double arc_len = M_PI * radius;
  const int n = std::max(8, static_cast<int>(std::ceil(arc_len / step)));
  const double start_angle = (y_from < y_to) ? -0.5 * M_PI : 0.5 * M_PI;
  const double dir = ((y_from < y_to) == bulge_right) ? 1.0 : -1.0;

  for (int i = 1; i <= n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    const double a = start_angle + dir * M_PI * t;
    out.push_back(Waypoint2D{cx + radius * std::cos(a), cy + radius * std::sin(a), aisle_index});
  }
}

}  // namespace

std::vector<Waypoint2D> generateInspectionPath(const GreenhouseWorld& world,
                                               uint8_t target_aisle,
                                               const Pose2D* current_pose,
                                               double sample_step) {
  std::vector<Waypoint2D> path;
  const auto& cfg = world.config();
  const auto aisles = world.aisleCentersY();
  if (aisles.empty()) {
    return path;
  }

  const double x_left = std::max(1.80, cfg.bed_x_min - 0.15);
  const double x_right = std::min(cfg.width - 1.80, cfg.bed_x_max + 0.15);

  if (target_aisle >= 1 && target_aisle <= aisles.size()) {
    const double y_aisle = aisles[target_aisle - 1];
    const Pose2D start = current_pose ? *current_pose : world.startPose();
    const bool enter_from_left =
        std::abs(start.x - x_left) <= std::abs(start.x - x_right);
    const double entry_x = enter_from_left ? x_left : x_right;
    const double exit_x = enter_from_left ? x_right : x_left;

    // Route around headland if currently inside a different aisle.
    if (std::abs(start.y - y_aisle) > 0.45) {
      const double headland_x = enter_from_left ? x_left : x_right;
      appendLine(path, start.x, start.y, headland_x, start.y, target_aisle, sample_step);
      appendLine(path, headland_x, start.y, headland_x, y_aisle, target_aisle, sample_step);
    } else {
      appendLine(path, start.x, start.y, entry_x, y_aisle, target_aisle, sample_step);
    }
    appendLine(path, entry_x, y_aisle, exit_x, y_aisle, target_aisle, sample_step);
    return path;
  }

  // Full serpentine inspection across all aisles.
  bool going_right = true;
  if (current_pose && std::hypot(current_pose->x - x_left, current_pose->y - aisles.front()) > 0.45) {
    // Move safely to headland then start aisle 1.
    const double hl_x = (std::abs(current_pose->x - x_left) <= std::abs(current_pose->x - x_right))
                            ? x_left
                            : x_right;
    appendLine(path, current_pose->x, current_pose->y, hl_x, current_pose->y, 1, sample_step);
    appendLine(path, hl_x, current_pose->y, hl_x, aisles.front(), 1, sample_step);
    going_right = (hl_x == x_left);
  }

  for (size_t i = 0; i < aisles.size(); ++i) {
    const uint8_t aisle_no = static_cast<uint8_t>(i + 1);
    const double y = aisles[i];
    const double xs = going_right ? x_left : x_right;
    const double xe = going_right ? x_right : x_left;
    appendLine(path, xs, y, xe, y, aisle_no, sample_step);

    if (i + 1 < aisles.size()) {
      appendSemicircleTurn(path, xe, y, aisles[i + 1], going_right,
                           static_cast<uint8_t>(i + 2), sample_step);
      going_right = !going_right;
    }
  }
  return path;
}

PurePursuitTracker::PurePursuitTracker(const PurePursuitConfig& config) : config_(config) {}

void PurePursuitTracker::setPath(std::vector<Waypoint2D> path) {
  path_ = std::move(path);
  nearest_idx_ = 0;
}

void PurePursuitTracker::resetProgress() {
  nearest_idx_ = 0;
}

PursuitOutput PurePursuitTracker::compute(const Pose2D& pose, double current_speed) {
  PursuitOutput out;
  if (path_.empty()) {
    out.reached_goal = true;
    return out;
  }

  // Search a bounded forward window to prevent jumping across parallel aisles.
  const size_t search_end = std::min(path_.size(), nearest_idx_ + 40);
  double best_dist = std::hypot(path_[nearest_idx_].x - pose.x, path_[nearest_idx_].y - pose.y);
  for (size_t i = nearest_idx_ + 1; i < search_end; ++i) {
    const double d = std::hypot(path_[i].x - pose.x, path_[i].y - pose.y);
    if (d < best_dist) {
      best_dist = d;
      nearest_idx_ = i;
    }
  }

  out.active_aisle = path_[nearest_idx_].aisle_index;
  out.progress_ratio =
      (path_.size() > 1)
          ? static_cast<double>(nearest_idx_) / static_cast<double>(path_.size() - 1)
          : 1.0;

  const auto& goal = path_.back();
  const double dist_to_goal = std::hypot(goal.x - pose.x, goal.y - pose.y);
  if (nearest_idx_ + 8 >= path_.size() && dist_to_goal <= config_.goal_tolerance) {
    out.reached_goal = true;
    out.progress_ratio = 1.0;
    out.command = Twist2D{0.0, 0.0};
    return out;
  }

  const double ld = std::clamp(config_.lookahead_min + config_.lookahead_gain * std::abs(current_speed),
                               config_.lookahead_min, config_.lookahead_max);

  size_t target_idx = nearest_idx_;
  for (size_t i = nearest_idx_; i < path_.size(); ++i) {
    const double d = std::hypot(path_[i].x - pose.x, path_[i].y - pose.y);
    target_idx = i;
    if (d >= ld) {
      break;
    }
  }

  const double dx = path_[target_idx].x - pose.x;
  const double dy = path_[target_idx].y - pose.y;
  const double target_angle = std::atan2(dy, dx);
  const double alpha = normalizeAngle(target_angle - pose.yaw);
  const double actual_ld = std::max(0.25, std::hypot(dx, dy));

  out.target_heading_error = alpha;

  // In-place alignment when heading error is large (e.g. start of single-aisle task).
  if (std::abs(alpha) > 1.15) {
    out.command.linear = 0.08;
    out.command.angular =
        std::clamp(1.6 * alpha, -config_.max_angular_vel, config_.max_angular_vel);
    return out;
  }

  const double curvature = 2.0 * std::sin(alpha) / actual_ld;
  double speed = config_.cruise_speed / (1.0 + 0.65 * std::abs(curvature));
  if (dist_to_goal < 1.1) {
    speed = std::min(speed, std::max(config_.min_speed, 0.72 * dist_to_goal));
  }
  speed = std::clamp(speed, config_.min_speed, config_.cruise_speed);

  out.command.linear = speed;
  out.command.angular =
      std::clamp(speed * curvature, -config_.max_angular_vel, config_.max_angular_vel);
  return out;
}

}  // namespace agri_rover
