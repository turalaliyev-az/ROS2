// Whether the robot's outline fits along a traverse (no ROS).
//
// The planners keep the traverse's centre line a circle's radius off
// obstacles: the circle inside the robot's outline (rover_bringup
// planning_radius), so that it goes through doors the robot fits through
// straight. But the outline reaches farther than that circle, ahead and at
// its corners (the real robot: 0.315 m to the side, 0.44 m ahead, 0.54 m to
// a front corner, from the axle), and between boxes brought into the hall
// the traverse went where the robot fits going straight but not turning:
// the controller saw its outline run into a box, stopped, and the same
// traverse was drawn again, 19 times (simulated changed hall, 2026-12-22).
//
// So the outline is moved along the traverse, heading along each leg, and
// turned on the spot where the traverse bends: the first place its edges
// cross an obstacle cell (254) is where the robot does not fit: the cells
// the controller's collision check looks at (Nav2 FootprintCollisionChecker).
// The robot's own surroundings at the start and the goal's are left out (it
// stands there already; a table is approached close on purpose).
#pragma once

#include <cstddef>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rover_traverse/straighten.hpp"

namespace rover_traverse
{

struct FitConfig
{
  double step = 0.10;           // m between outline positions along a leg
  double turn_step = 0.087;     // rad (5 deg) between headings turning on the spot
  double min_turn = 0.26;       // rad (15 deg): smaller bends are driven through
  double skip_start = 0.30;     // m of the traverse from the robot left out
  double skip_end = 0.40;       // m before the goal left out
  double horizon = 1e9;         // m along the traverse checked at most
};

struct Misfit
{
  bool found = false;
  double x = 0.0;               // where the robot's centre is when it doesn't fit
  double y = 0.0;
  double heading = 0.0;
  double along = 0.0;           // m along the traverse from its start
  bool turning = false;         // while turning on the spot at a bend
};

/// The first place along `points` (a traverse, from the robot; simplified to
/// its bends within 5 cm first) where the outline (robot frame: x ahead)
/// crosses a lethal cell of `costmap`.
Misfit first_misfit(const std::vector<Point> & points, const std::vector<Point> & outline,
                    const nav2_costmap_2d::Costmap2D & costmap, const FitConfig & cfg = {});

/// Whether the outline's edges at (x, y, heading) cross a lethal cell.
bool outline_hits(const std::vector<Point> & outline, double x, double y, double heading,
                  const nav2_costmap_2d::Costmap2D & costmap);

}  // namespace rover_traverse
