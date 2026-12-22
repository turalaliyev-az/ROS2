#include "rover_traverse/straighten.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_costmap_2d/cost_values.hpp"

namespace rover_traverse
{

using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

unsigned char cost_at(const nav2_costmap_2d::Costmap2D & costmap, double x, double y,
                      const StraightenConfig & cfg)
{
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap.worldToMap(x, y, mx, my)) {
    return LETHAL_OBSTACLE;
  }
  const unsigned char c = costmap.getCost(mx, my);
  if (c == NO_INFORMATION) {
    return cfg.allow_unknown ? cfg.comfort_cost : LETHAL_OBSTACLE;
  }
  return c;
}

bool leg_clear(const nav2_costmap_2d::Costmap2D & costmap, const Point & a, const Point & b,
               unsigned char limit, const StraightenConfig & cfg)
{
  const double len = std::hypot(b.x - a.x, b.y - a.y);
  const double step = 0.5 * costmap.getResolution();
  const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
  for (int k = 0; k <= n; ++k) {
    const double t = static_cast<double>(k) / n;
    const unsigned char c = cost_at(costmap, a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), cfg);
    if (c >= INSCRIBED_INFLATED_OBSTACLE || c > limit) {
      return false;
    }
  }
  return true;
}

std::vector<std::size_t> straighten(const std::vector<Point> & path,
                                    const nav2_costmap_2d::Costmap2D & costmap,
                                    const StraightenConfig & cfg)
{
  std::vector<std::size_t> corners;
  const std::size_t n = path.size();
  if (n == 0) {
    return corners;
  }
  std::vector<unsigned char> cost(n);
  for (std::size_t i = 0; i < n; ++i) {
    cost[i] = cost_at(costmap, path[i].x, path[i].y, cfg);
  }
  std::size_t i = 0;
  corners.push_back(0);
  while (i + 1 < n) {
    std::size_t next = i + 1;   // the planned path's own next point, always
    for (std::size_t j = n - 1; j > i + 1; --j) {
      const unsigned char limit = std::max({cfg.comfort_cost, cost[i], cost[j]});
      if (leg_clear(costmap, path[i], path[j], limit, cfg)) {
        next = j;
        break;
      }
    }
    corners.push_back(next);
    i = next;
  }
  // Points that ended up in a straight line (consecutive path points) are
  // one leg: keep only where the heading turns.
  std::vector<std::size_t> kept{corners.front()};
  for (std::size_t k = 1; k + 1 < corners.size(); ++k) {
    const Point & a = path[kept.back()];
    const Point & b = path[corners[k]];
    const Point & c = path[corners[k + 1]];
    const double cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    const double base = std::hypot(c.x - a.x, c.y - a.y);
    // b more than 1 cm off the line a-c: a corner.
    if (base < 1e-9 || std::abs(cross) / base > 0.01 ||
        !leg_clear(costmap, a, c, std::max({cfg.comfort_cost,
                                            cost[kept.back()], cost[corners[k + 1]]}), cfg))
    {
      kept.push_back(corners[k]);
    }
  }
  if (corners.size() > 1) {
    kept.push_back(corners.back());
  }
  return kept;
}

std::vector<Point> densify(const std::vector<Point> & corners, double step)
{
  std::vector<Point> out;
  if (corners.empty()) {
    return out;
  }
  out.push_back(corners.front());
  for (std::size_t k = 1; k < corners.size(); ++k) {
    const Point & a = corners[k - 1];
    const Point & b = corners[k];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
    for (int s = 1; s <= n; ++s) {
      const double t = static_cast<double>(s) / n;
      out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
    }
  }
  return out;
}

}  // namespace rover_traverse
