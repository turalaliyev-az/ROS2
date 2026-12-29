// The traverse: a planned path pulled into straight legs.
//
// Nav2's planners keep a path off obstacles by the inflation's cost, which
// bends it into many short legs (Theta*: 6-9 on the simulated hall), and
// NavFn's grid paths wander. The robot follows straight legs more exactly
// and an operator can see where it will go. Pulling the string from each
// corner to the farthest point of the path it can see:
//  - no cell of a leg is in collision for the robot's circle (253, 254) or
//    off the map;
//  - no cell of a leg costs more than `comfort_cost` (a set distance off
//    everything), unless one of the leg's own ends, a point of the planned
//    path, is costlier: where the path had to go close (a doorway), the
//    leg may run as close as the path went there, and no closer - and for no
//    longer than the path did (`above_slack` more). Without that a robot
//    starting beside a wall, or off a taught way it had left to go round
//    someone (rover_tracks), kept that far off all the way to the goal
//    (simulation, 2026-12-29).
// (Holding every leg to the planned path's own cost between its ends kept
// Theta*'s zigzags between inflated furniture: 6-7 legs, +-20 deg, in the
// simulated hall, 2026-12-21.)
// Unknown cells count as comfort_cost when the planner may cross them
// (mapping as it goes), else as blocked.
#pragma once

#include <cstddef>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"

namespace rover_traverse
{

struct Point
{
  double x;
  double y;
};

struct StraightenConfig
{
  // Inflation cost a straight leg may always run at. With the robot's
  // inflation (cost_scaling_factor 3) 128 is ~0.23 m beyond the radius the
  // planners keep: room for the controller to swing round a corner.
  unsigned char comfort_cost = 128;
  bool allow_unknown = true;
  // How much longer (m) than the planned path a leg may run above it.
  double above_slack = 0.3;
};

/// The cost a leg is judged by at a world point: LETHAL off the map; unknown
/// as comfort_cost or LETHAL (allow_unknown).
unsigned char cost_at(const nav2_costmap_2d::Costmap2D & costmap, double x, double y,
                      const StraightenConfig & cfg);

/// Whether the straight leg a-b has no cell above `limit` and none in
/// collision (sampled every half cell).
bool leg_clear(const nav2_costmap_2d::Costmap2D & costmap, const Point & a, const Point & b,
               unsigned char limit, const StraightenConfig & cfg);

/// How much of the leg a-b (m) costs more than comfort_cost.
double length_above(const nav2_costmap_2d::Costmap2D & costmap, const Point & a, const Point & b,
                    const StraightenConfig & cfg);

/// The corners of the traverse: indices into `path`, first and last included.
/// Consecutive points of the path are always joined, so it never fails.
std::vector<std::size_t> straighten(const std::vector<Point> & path,
                                    const nav2_costmap_2d::Costmap2D & costmap,
                                    const StraightenConfig & cfg);

/// Points along the legs through `corners` at most `step` apart (corners kept
/// exactly): Nav2 checks a path pose by pose.
std::vector<Point> densify(const std::vector<Point> & corners, double step);

}  // namespace rover_traverse
