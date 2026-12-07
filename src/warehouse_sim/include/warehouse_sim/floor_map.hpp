// The warehouse floor as an occupancy map for the rover's navigation (and
// the simulator's lidar), drawn from the same geometry as everything else.
// The map frame is the warehouse frame. No ROS here.
//
//   rack            solid
//   stacker aisle   filled in front of the rack up to the fence: a no-go zone
//                   the planner never routes through (the stacker runs there)
//   I/O bay         two guide walls across the fence from the aisle: the
//                   rover docks between them (and finds the bay by them)
//   stations        a table at receiving and at dispatch, pillars for AMCL
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "warehouse_sim/rack.hpp"
#include "warehouse_sim/route_graph.hpp"

namespace warehouse_sim
{

struct BaySpec
{
  double half_width = 0.45;    // guide wall centre lines from the bay's centre line (rover 0.75 wide)
  double from_y = -1.45;       // guides run from here to the fence
  double fence_y = -0.62;      // the aisle's fence (the docked rover's nose stays short of it)
  double wall = 0.05;          // guide thickness
};

struct MapSpec
{
  RackGeometry rack;
  FloorLayout floor;
  BaySpec bay;
  double resolution = 0.05;
  double x_min = -4.2, x_max = 5.8;
  double y_min = -3.6, y_max = 0.75;
};

// An axis-aligned solid on the floor (m, the warehouse frame).
struct Rect
{
  double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
};

// Everything solid on the floor, as the lidar sees it: the map is drawn from
// these, and the simulated lidar casts its rays against them exactly.
std::vector<Rect> floor_rects(const MapSpec & spec);

// Distance along a ray from (x, y) at `angle` to the first solid it meets,
// or a negative number if none within max_range.
double cast_ray(const std::vector<Rect> & solids, double x, double y, double angle,
  double max_range);

struct OccupancyMap
{
  int width = 0;
  int height = 0;
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<uint8_t> occupied;   // row 0 = the bottom (y_min), as map coordinates go

  bool at(double x, double y) const;   // occupied (outside the map counts as occupied)
};

OccupancyMap render_floor(const MapSpec & spec);

// map_server's format: <prefix>.pgm and <prefix>.yaml (image named by its base name).
bool write_map(const OccupancyMap & map, const std::string & prefix, std::string & error);

}  // namespace warehouse_sim
