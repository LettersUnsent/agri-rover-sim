#include "agri_rover_core/grid_astar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

namespace agri_rover {

namespace {

struct GridCoord {
  int gx{0};
  int gy{0};
};

uint8_t nearestAisleIndex(const std::vector<double>& aisles, double y) {
  uint8_t best_idx = 1;
  double best_d = 1e9;
  for (size_t i = 0; i < aisles.size(); ++i) {
    const double d = std::abs(aisles[i] - y);
    if (d < best_d) {
      best_d = d;
      best_idx = static_cast<uint8_t>(i + 1);
    }
  }
  return best_idx;
}

bool segmentClear(const GreenhouseWorld& world, double x0, double y0, double x1, double y1,
                  double inflated_r) {
  const double dist = std::hypot(x1 - x0, y1 - y0);
  const int steps = std::max(2, static_cast<int>(std::ceil(dist / 0.10)));
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const double px = x0 + t * (x1 - x0);
    const double py = y0 + t * (y1 - y0);
    if (world.collides(px, py, inflated_r, false)) {
      return false;
    }
  }
  return true;
}

}  // namespace

GridAStarPlanner::GridAStarPlanner(const AStarConfig& config) : config_(config) {}

std::vector<Waypoint2D> GridAStarPlanner::plan(const GreenhouseWorld& world,
                                               const Pose2D& start,
                                               const Pose2D& goal) const {
  const auto& cfg = world.config();
  const double res = config_.resolution;
  const int cols = std::max(4, static_cast<int>(std::ceil(cfg.width / res)));
  const int rows = std::max(4, static_cast<int>(std::ceil(cfg.height / res)));
  const double inflated_r = cfg.rover_radius + config_.inflation_margin;

  auto toIdx = [cols](int gx, int gy) { return gy * cols + gx; };
  auto cellCenter = [res](int gx, int gy) {
    return std::pair<double, double>{(gx + 0.5) * res, (gy + 0.5) * res};
  };

  std::vector<uint8_t> blocked(static_cast<size_t>(cols * rows), 0);
  std::vector<double> extra_cost(static_cast<size_t>(cols * rows), 1.0);

  for (int gy = 0; gy < rows; ++gy) {
    for (int gx = 0; gx < cols; ++gx) {
      const auto [wx, wy] = cellCenter(gx, gy);
      const int idx = toIdx(gx, gy);
      if (world.collides(wx, wy, inflated_r, false)) {
        blocked[static_cast<size_t>(idx)] = 1;
        continue;
      }
      // Prefer routes that avoid slippery puddles and patrolling workers.
      for (const auto& obs : world.obstacles()) {
        const double d = std::hypot(wx - obs.x, wy - obs.y);
        if (obs.type == ObstacleType::Puddle && d < obs.radius + 0.25) {
          extra_cost[static_cast<size_t>(idx)] = std::max(extra_cost[static_cast<size_t>(idx)], 1.85);
        } else if (obs.type == ObstacleType::Worker && d < obs.radius + inflated_r + 0.35) {
          extra_cost[static_cast<size_t>(idx)] = std::max(extra_cost[static_cast<size_t>(idx)], 2.40);
        }
      }
    }
  }

  auto snapToFree = [&](double wx, double wy) -> GridCoord {
    int sx = std::clamp(static_cast<int>(wx / res), 0, cols - 1);
    int sy = std::clamp(static_cast<int>(wy / res), 0, rows - 1);
    if (!blocked[static_cast<size_t>(toIdx(sx, sy))]) {
      return GridCoord{sx, sy};
    }
    for (int r = 1; r <= 6; ++r) {
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int nx = sx + dx;
          const int ny = sy + dy;
          if (nx >= 0 && nx < cols && ny >= 0 && ny < rows &&
              !blocked[static_cast<size_t>(toIdx(nx, ny))]) {
            return GridCoord{nx, ny};
          }
        }
      }
    }
    return GridCoord{sx, sy};
  };

  const GridCoord sc = snapToFree(start.x, start.y);
  const GridCoord gc = snapToFree(goal.x, goal.y);
  const int start_idx = toIdx(sc.gx, sc.gy);
  const int goal_idx = toIdx(gc.gx, gc.gy);

  if (blocked[static_cast<size_t>(start_idx)] || blocked[static_cast<size_t>(goal_idx)]) {
    return {};
  }

  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> g_score(static_cast<size_t>(cols * rows), inf);
  std::vector<int> parent(static_cast<size_t>(cols * rows), -1);
  std::vector<uint8_t> closed(static_cast<size_t>(cols * rows), 0);

  using PQItem = std::pair<double, int>;
  std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> open;

  auto heuristic = [gc, res](int gx, int gy) {
    return std::hypot(static_cast<double>(gx - gc.gx), static_cast<double>(gy - gc.gy)) * res;
  };

  g_score[static_cast<size_t>(start_idx)] = 0.0;
  open.push({heuristic(sc.gx, sc.gy), start_idx});

  static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  static constexpr double kStepMult[8] = {1.0, 1.0, 1.0, 1.0, 1.41421356, 1.41421356, 1.41421356, 1.41421356};

  bool found = false;
  while (!open.empty()) {
    const int cur = open.top().second;
    open.pop();
    if (closed[static_cast<size_t>(cur)]) {
      continue;
    }
    closed[static_cast<size_t>(cur)] = 1;
    if (cur == goal_idx) {
      found = true;
      break;
    }

    const int cx = cur % cols;
    const int cy = cur / cols;

    for (int d = 0; d < 8; ++d) {
      const int nx = cx + kDx[d];
      const int ny = cy + kDy[d];
      if (nx < 0 || nx >= cols || ny < 0 || ny >= rows) {
        continue;
      }
      const int nidx = toIdx(nx, ny);
      if (closed[static_cast<size_t>(nidx)] || blocked[static_cast<size_t>(nidx)]) {
        continue;
      }
      // Prevent diagonal corner cutting across crop beds or crates.
      if (d >= 4) {
        if (blocked[static_cast<size_t>(toIdx(cx + kDx[d], cy))] ||
            blocked[static_cast<size_t>(toIdx(cx, cy + kDy[d]))]) {
          continue;
        }
      }

      const double tentative_g =
          g_score[static_cast<size_t>(cur)] + res * kStepMult[d] * extra_cost[static_cast<size_t>(nidx)];
      if (tentative_g < g_score[static_cast<size_t>(nidx)]) {
        g_score[static_cast<size_t>(nidx)] = tentative_g;
        parent[static_cast<size_t>(nidx)] = cur;
        open.push({tentative_g + heuristic(nx, ny), nidx});
      }
    }
  }

  if (!found) {
    return {};
  }

  // Reconstruct raw grid path
  std::vector<std::pair<double, double>> raw;
  for (int cur = goal_idx; cur != -1; cur = parent[static_cast<size_t>(cur)]) {
    raw.push_back(cellCenter(cur % cols, cur / cols));
  }
  std::reverse(raw.begin(), raw.end());
  raw.front() = {start.x, start.y};
  raw.back() = {goal.x, goal.y};

  // Line-of-sight string pulling to remove grid staircases
  std::vector<std::pair<double, double>> key_pts;
  key_pts.push_back(raw.front());
  size_t anchor = 0;
  while (anchor + 1 < raw.size()) {
    size_t furthest = anchor + 1;
    for (size_t probe = raw.size() - 1; probe > anchor + 1; --probe) {
      if (segmentClear(world, raw[anchor].first, raw[anchor].second,
                       raw[probe].first, raw[probe].second, inflated_r)) {
        furthest = probe;
        break;
      }
    }
    key_pts.push_back(raw[furthest]);
    anchor = furthest;
  }

  // Densify uniformly for smooth Pure Pursuit tracking
  const auto aisles = world.aisleCentersY();
  std::vector<Waypoint2D> out;
  for (size_t i = 0; i + 1 < key_pts.size(); ++i) {
    const double x0 = key_pts[i].first;
    const double y0 = key_pts[i].second;
    const double x1 = key_pts[i + 1].first;
    const double y1 = key_pts[i + 1].second;
    const double d = std::hypot(x1 - x0, y1 - y0);
    const int n = std::max(1, static_cast<int>(std::ceil(d / config_.sample_step)));
    for (int k = (out.empty() ? 0 : 1); k <= n; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(n);
      const double px = x0 + t * (x1 - x0);
      const double py = y0 + t * (y1 - y0);
      out.push_back(Waypoint2D{px, py, nearestAisleIndex(aisles, py)});
    }
  }
  if (out.empty()) {
    out.push_back(Waypoint2D{goal.x, goal.y, nearestAisleIndex(aisles, goal.y)});
  }
  return out;
}

}  // namespace agri_rover
