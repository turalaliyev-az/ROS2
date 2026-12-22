#include "rover_traverse/footprint_fit.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_costmap_2d/cost_values.hpp"

namespace rover_traverse
{

namespace
{

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double seg_dist(const Point & p, const Point & a, const Point & b)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double n = dx * dx + dy * dy;
  const double t = n == 0.0 ? 0.0 : std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / n, 0.0, 1.0);
  return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

// Douglas-Peucker: the traverse's real bends, not a grid path's kinks.
void simplify(const std::vector<Point> & pts, std::size_t i, std::size_t j, double tol,
              std::vector<bool> & keep)
{
  double worst = 0.0;
  std::size_t at = i;
  for (std::size_t k = i + 1; k < j; ++k) {
    const double d = seg_dist(pts[k], pts[i], pts[j]);
    if (d > worst) {
      worst = d;
      at = k;
    }
  }
  if (worst > tol) {
    keep[at] = true;
    simplify(pts, i, at, tol, keep);
    simplify(pts, at, j, tol, keep);
  }
}

}  // namespace

// As Nav2's FootprintCollisionChecker, which the controller (RPP) stops by:
// the cells under the outline's edges.
bool outline_hits(const std::vector<Point> & outline, double x, double y, double heading,
                  const nav2_costmap_2d::Costmap2D & costmap)
{
  if (outline.size() < 3) {
    return false;
  }
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  const double step = costmap.getResolution() * 0.5;
  for (std::size_t i = 0; i < outline.size(); ++i) {
    const Point & p = outline[i];
    const Point & q = outline[(i + 1) % outline.size()];
    const Point a{x + c * p.x - s * p.y, y + s * p.x + c * p.y};
    const Point b{x + c * q.x - s * q.y, y + s * q.x + c * q.y};
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
    for (int k = 0; k <= n; ++k) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (costmap.worldToMap(a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n, mx, my) &&
        costmap.getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE)
      {
        return true;
      }
    }
  }
  return false;
}

Misfit first_misfit(const std::vector<Point> & raw, const std::vector<Point> & outline,
                    const nav2_costmap_2d::Costmap2D & costmap, const FitConfig & cfg)
{
  Misfit m;
  if (raw.size() < 2 || outline.size() < 3) {
    return m;
  }
  std::vector<bool> keep(raw.size(), false);
  keep.front() = keep.back() = true;
  simplify(raw, 0, raw.size() - 1, 0.05, keep);
  std::vector<Point> points;
  for (std::size_t i = 0; i < raw.size(); ++i) {
    if (keep[i]) {
      points.push_back(raw[i]);
    }
  }
  double total = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    total += std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
  }
  const double end = std::min(total - cfg.skip_end, cfg.horizon);
  double along = 0.0;
  double prev_heading = 0.0;
  bool have_prev = false;
  for (std::size_t i = 1; i < points.size() && along <= end; ++i) {
    const Point & a = points[i - 1];
    const Point & b = points[i];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    if (len < 1e-6) {
      continue;
    }
    const double heading = std::atan2(b.y - a.y, b.x - a.x);
    // A bend: the robot turns on the spot at a to the new heading.
    if (have_prev && std::abs(wrap(heading - prev_heading)) >= cfg.min_turn &&
      along >= cfg.skip_start)
    {
      const double turn = wrap(heading - prev_heading);
      const int n = std::max(1, static_cast<int>(std::ceil(std::abs(turn) / cfg.turn_step)));
      for (int k = 1; k < n; ++k) {
        const double h = prev_heading + turn * k / n;
        if (outline_hits(outline, a.x, a.y, h, costmap)) {
          return {true, a.x, a.y, wrap(h), along, true};
        }
      }
    }
    const int n = std::max(1, static_cast<int>(std::ceil(len / cfg.step)));
    for (int k = 0; k <= n; ++k) {
      const double d = along + len * k / n;
      if (d < cfg.skip_start) {
        continue;
      }
      if (d > end) {
        break;
      }
      const double x = a.x + (b.x - a.x) * k / n;
      const double y = a.y + (b.y - a.y) * k / n;
      if (outline_hits(outline, x, y, heading, costmap)) {
        return {true, x, y, heading, d, false};
      }
    }
    along += len;
    prev_heading = heading;
    have_prev = true;
  }
  return m;
}

}  // namespace rover_traverse
