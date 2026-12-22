// Test worlds: a grid with walls and boxes, and a lidar ray-cast into it.
#pragma once

#include <cmath>
#include <vector>

#include "rover_localization/field.hpp"

namespace rover_localization
{
namespace test
{

struct World
{
  GridInfo info;
  std::vector<int8_t> cells;

  World(double w, double h, double res = 0.05)
  {
    info.width = static_cast<int>(std::lround(w / res));
    info.height = static_cast<int>(std::lround(h / res));
    info.resolution = res;
    info.origin_x = -1.0;
    info.origin_y = -2.0;
    cells.assign(info.size(), 0);
  }

  void box(double x0, double y0, double x1, double y1, int8_t v = 100)
  {
    for (double y = y0; y <= y1 + 1e-9; y += info.resolution / 2) {
      for (double x = x0; x <= x1 + 1e-9; x += info.resolution / 2) {
        int cx = 0, cy = 0;
        if (info.to_cell(x, y, cx, cy)) {
          cells[info.index(cx, cy)] = v;
        }
      }
    }
  }

  // The walls of the whole grid, 10 cm thick.
  void walls()
  {
    const double x0 = info.origin_x, y0 = info.origin_y;
    const double x1 = x0 + info.width * info.resolution - 0.01;
    const double y1 = y0 + info.height * info.resolution - 0.01;
    box(x0, y0, x1, y0 + 0.1);
    box(x0, y1 - 0.1, x1, y1);
    box(x0, y0, x0 + 0.1, y1);
    box(x1 - 0.1, y0, x1, y1);
  }

  bool occupied(double x, double y) const
  {
    int cx = 0, cy = 0;
    return !info.to_cell(x, y, cx, cy) || cells[info.index(cx, cy)] >= kOccupied;
  }

  // Ranges of a 360 degree lidar at `laser`, n rays from angle_min = -pi.
  std::vector<float> scan(const Pose2 & laser, int n = 450, double max_range = 12.0) const
  {
    std::vector<float> out(static_cast<std::size_t>(n), INFINITY);
    for (int k = 0; k < n; ++k) {
      const double a = laser.yaw - M_PI + k * (2 * M_PI / n);
      for (double r = 0.05; r <= max_range; r += 0.01) {
        if (occupied(laser.x + r * std::cos(a), laser.y + r * std::sin(a))) {
          out[static_cast<std::size_t>(k)] = static_cast<float>(r);
          break;
        }
      }
    }
    return out;
  }

  // The scan as points in the robot frame (lidar at the robot's centre).
  std::vector<Point2> points(const Pose2 & robot, int n = 450) const
  {
    const std::vector<float> r = scan(robot, n);
    std::vector<Point2> out;
    for (int k = 0; k < n; ++k) {
      const double d = r[static_cast<std::size_t>(k)];
      if (std::isfinite(d)) {
        const double a = -M_PI + k * (2 * M_PI / n);
        out.push_back({d * std::cos(a), d * std::sin(a)});
      }
    }
    return out;
  }
};

}  // namespace test
}  // namespace rover_localization
