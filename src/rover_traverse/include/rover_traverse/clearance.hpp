// Whether the traverse the robot follows is still clear.
//
// Nav2's IsPathValid asks only whether a pose of the path is in collision
// for the robot's circle. A box put down beside a straight leg, closer than
// the planners would ever pass it, left the leg "valid", and the robot drove
// by it at 11 cm (simulated hall, 2026-12-21). So the traverse is kept only
// while no point still ahead of the robot
//  - is in collision (cost 253, 254) and was not when drawn, or
//  - costs more than when the traverse was drawn, beyond comfort_cost and a
//    slack for sensor noise: an obstacle has come nearer than the legs keep.
// Where the traverse had to go close (a doorway) it may stay that close.
#pragma once

#include <cstddef>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rover_traverse/straighten.hpp"

namespace rover_traverse
{

struct ClearanceConfig
{
  // As the straightener's comfort_cost: a leg runs at most this close.
  unsigned char comfort_cost = 128;
  // Cost a point may rise by, over max(comfort_cost, cost when drawn),
  // before the traverse is drawn again. With the robot's inflation
  // (cost_scaling_factor 3) 20 above 128 is ~5 cm nearer.
  unsigned char slack = 20;
  bool allow_unknown = true;
};

/// The cost a point of the traverse is judged by: unknown and off the map
/// as comfort_cost when the planner may cross unknown space, else LETHAL.
unsigned char seen_cost(const nav2_costmap_2d::Costmap2D & costmap, double x, double y,
                        const ClearanceConfig & cfg);

/// Costs of the points along the traverse.
std::vector<unsigned char> seen_costs(const std::vector<Point> & points,
                                      const nav2_costmap_2d::Costmap2D & costmap,
                                      const ClearanceConfig & cfg);

/// The first index from `from` on where the traverse is no longer clear
/// (`drawn` = costs when it was drawn, `now` = costs now), or now.size()
/// if it is clear.
std::size_t first_blocked(const std::vector<unsigned char> & drawn,
                          const std::vector<unsigned char> & now, std::size_t from,
                          const ClearanceConfig & cfg);

/// The index of the point nearest to (x, y); 0 for an empty traverse.
std::size_t nearest(const std::vector<Point> & points, double x, double y);

}  // namespace rover_traverse
