#include "rover_traverse/clearance.hpp"

#include <algorithm>
#include <limits>

#include "nav2_costmap_2d/cost_values.hpp"

namespace rover_traverse
{

using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

unsigned char seen_cost(const nav2_costmap_2d::Costmap2D & costmap, double x, double y,
                        const ClearanceConfig & cfg)
{
  const unsigned char unknown = cfg.allow_unknown ? cfg.comfort_cost : LETHAL_OBSTACLE;
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap.worldToMap(x, y, mx, my)) {
    return unknown;
  }
  const unsigned char c = costmap.getCost(mx, my);
  return c == NO_INFORMATION ? unknown : c;
}

std::vector<unsigned char> seen_costs(const std::vector<Point> & points,
                                      const nav2_costmap_2d::Costmap2D & costmap,
                                      const ClearanceConfig & cfg)
{
  std::vector<unsigned char> out;
  out.reserve(points.size());
  for (const auto & p : points) {
    out.push_back(seen_cost(costmap, p.x, p.y, cfg));
  }
  return out;
}

std::size_t first_blocked(const std::vector<unsigned char> & drawn,
                          const std::vector<unsigned char> & now, std::size_t from,
                          const ClearanceConfig & cfg)
{
  for (std::size_t i = from; i < now.size(); ++i) {
    const unsigned char then = i < drawn.size() ? drawn[i] : cfg.comfort_cost;
    if (now[i] >= INSCRIBED_INFLATED_OBSTACLE) {
      if (then < INSCRIBED_INFLATED_OBSTACLE) {
        return i;
      }
      continue;  // drawn so (a start or goal by a wall): redrawing would not help
    }
    const int limit = std::max(cfg.comfort_cost, then) + cfg.slack;
    if (now[i] > limit) {
      return i;
    }
  }
  return now.size();
}

std::size_t nearest(const std::vector<Point> & points, double x, double y)
{
  std::size_t best = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double dx = points[i].x - x;
    const double dy = points[i].y - y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best = i;
    }
  }
  return best;
}

}  // namespace rover_traverse
