#include "warehouse_sim/floor_map.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <utility>

namespace warehouse_sim
{

namespace
{

void fill(OccupancyMap & m, double x0, double y0, double x1, double y1)
{
  const int c0 = std::max(0, static_cast<int>(std::floor((std::min(x0, x1) - m.origin_x) /
    m.resolution)));
  const int c1 = std::min(m.width - 1, static_cast<int>(std::ceil((std::max(x0, x1) -
    m.origin_x) / m.resolution)) - 1);
  const int r0 = std::max(0, static_cast<int>(std::floor((std::min(y0, y1) - m.origin_y) /
    m.resolution)));
  const int r1 = std::min(m.height - 1, static_cast<int>(std::ceil((std::max(y0, y1) -
    m.origin_y) / m.resolution)) - 1);
  for (int r = r0; r <= r1; ++r) {
    for (int c = c0; c <= c1; ++c) {
      m.occupied[static_cast<size_t>(r) * m.width + c] = 1;
    }
  }
}

}  // namespace

bool OccupancyMap::at(double x, double y) const
{
  const int c = static_cast<int>(std::floor((x - origin_x) / resolution));
  const int r = static_cast<int>(std::floor((y - origin_y) / resolution));
  if (c < 0 || r < 0 || c >= width || r >= height) {
    return true;
  }
  return occupied[static_cast<size_t>(r) * width + c] != 0;
}

std::vector<Rect> floor_rects(const MapSpec & s)
{
  std::vector<Rect> out;
  auto add = [&out](double x0, double y0, double x1, double y1) {
      out.push_back(Rect{std::min(x0, x1), std::min(y0, y1), std::max(x0, x1), std::max(y0, y1)});
    };
  const double wall = 0.10;
  add(s.x_min, s.y_min, s.x_max, s.y_min + wall);         // outer walls
  add(s.x_min, s.y_max - wall, s.x_max, s.y_max);
  add(s.x_min, s.y_min, s.x_min + wall, s.y_max);
  add(s.x_max - wall, s.y_min, s.x_max, s.y_max);

  const RackGeometry & r = s.rack;
  const double rack_end = r.x0 + r.columns * r.cell_width;
  // The rack, the space behind it, and the stacker's aisle up to its fence.
  const double aisle_from = s.floor.io_x - s.bay.half_width - s.bay.wall;
  add(aisle_from, s.bay.fence_y, rack_end + 0.40, s.y_max);
  // The I/O bay's guides, across the fence from the aisle.
  const double gw = s.bay.wall / 2.0;
  for (const double side : {-1.0, 1.0}) {
    const double gx = s.floor.io_x + side * s.bay.half_width;
    add(gx - gw, s.bay.from_y, gx + gw, s.bay.fence_y);
  }
  // A table at receiving (west of it) and at dispatch (east of it), its edge
  // 0.65 m from where the rover stops: 0.38 m from its nose, beyond the 30 cm
  // its collision monitor stops it for (FrontStop).
  add(s.floor.receiving_x - 0.90, s.floor.lane_y - 0.30, s.floor.receiving_x - 0.65,
    s.floor.lane_y + 0.30);
  add(s.floor.dispatch_x + 0.65, s.floor.lane_y - 0.30, s.floor.dispatch_x + 0.90,
    s.floor.lane_y + 0.30);
  // Pillars: something for AMCL to hold on to in the open floor.
  for (const auto & p : {std::pair<double, double>{1.5, -3.30}, {3.2, -1.40}, {-3.6, -0.90},
      {5.3, -1.60}})
  {
    add(p.first - 0.10, p.second - 0.10, p.first + 0.10, p.second + 0.10);
  }
  return out;
}

double cast_ray(const std::vector<Rect> & solids, double x, double y, double angle,
  double max_range)
{
  const double dx = std::cos(angle), dy = std::sin(angle);
  double best = max_range;
  bool hit = false;
  for (const Rect & r : solids) {
    // Slabs: the ray is inside the box for t in [t_in, t_out].
    double t_in = 0.0, t_out = best;
    bool miss = false;
    for (int axis = 0; axis < 2 && !miss; ++axis) {
      const double o = axis == 0 ? x : y, d = axis == 0 ? dx : dy;
      const double lo = axis == 0 ? r.x0 : r.y0, hi = axis == 0 ? r.x1 : r.y1;
      if (std::abs(d) < 1e-12) {
        miss = o < lo || o > hi;
        continue;
      }
      double t0 = (lo - o) / d, t1 = (hi - o) / d;
      if (t0 > t1) {
        std::swap(t0, t1);
      }
      t_in = std::max(t_in, t0);
      t_out = std::min(t_out, t1);
      miss = t_in > t_out;
    }
    if (!miss && t_in > 0.0 && t_in <= best) {   // starting inside a solid sees nothing of it
      best = t_in;
      hit = true;
    }
  }
  return hit ? best : -1.0;
}

OccupancyMap render_floor(const MapSpec & s)
{
  OccupancyMap m;
  m.resolution = s.resolution;
  m.origin_x = s.x_min;
  m.origin_y = s.y_min;
  m.width = static_cast<int>(std::lround((s.x_max - s.x_min) / s.resolution));
  m.height = static_cast<int>(std::lround((s.y_max - s.y_min) / s.resolution));
  m.occupied.assign(static_cast<size_t>(m.width) * m.height, 0);
  for (const Rect & r : floor_rects(s)) {
    fill(m, r.x0, r.y0, r.x1, r.y1);
  }
  return m;
}

bool write_map(const OccupancyMap & m, const std::string & prefix, std::string & error)
{
  std::ofstream pgm(prefix + ".pgm", std::ios::binary);
  if (!pgm) {
    error = "cannot write " + prefix + ".pgm";
    return false;
  }
  pgm << "P5\n" << m.width << " " << m.height << "\n255\n";
  // PGM rows run top down: the top row is the map's highest y.
  for (int row = m.height - 1; row >= 0; --row) {
    for (int c = 0; c < m.width; ++c) {
      const char v = m.occupied[static_cast<size_t>(row) * m.width + c] ? 0 : static_cast<char>(254);
      pgm.put(v);
    }
  }
  const std::string base = prefix.substr(prefix.find_last_of('/') + 1);
  std::ofstream yaml(prefix + ".yaml");
  if (!yaml) {
    error = "cannot write " + prefix + ".yaml";
    return false;
  }
  yaml << "image: " << base << ".pgm\n"
       << "mode: trinary\n"
       << "resolution: " << m.resolution << "\n"
       << "origin: [" << m.origin_x << ", " << m.origin_y << ", 0]\n"
       << "negate: 0\n"
       << "occupied_thresh: 0.65\n"
       << "free_thresh: 0.196\n";
  return static_cast<bool>(pgm) && static_cast<bool>(yaml);
}

}  // namespace warehouse_sim
