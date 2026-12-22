// Getting the robot out of a tight spot (no ROS).
//
// Between boxes brought into the hall the robot stopped a few centimetres
// from one (simulated changed hall, 2026-12-22): the controller would not
// turn there (its outline would hit the box) nor drive on, Nav2's BackUp
// would not back into it, and nothing else moved the robot: it stood there
// until the trip and the trip home failed. Here the robot looks for the
// smallest move along its heading, ahead or back, after which it can turn on
// the spot all the way round; failing that, the move (straight, or a turn on
// the spot) that leaves the most room. No move may bring the outline nearer
// to anything than it is (or than `margin`, if it is farther): a robot
// already touching something may move away from it, never into it.
//
// Obstacles are the centres of the costmap's lethal cells; a cell counts
// half its size nearer than its centre.
#pragma once

#include <optional>
#include <vector>

#include "rover_traverse/straighten.hpp"

namespace rover_traverse
{

struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct UnwedgeConfig
{
  double max_dist = 0.5;       // m a straight move goes at most, ahead or back
  double dist_step = 0.05;     // m between the straight moves tried
  double max_turn = 1.57;      // rad a turn on the spot goes at most, either way
  double turn_step = 0.175;    // rad (10 deg) between the turns tried
  double sample = 0.02;        // m (and sample / 0.3 m rad) between the poses checked along a move
  double margin = 0.03;        // m: free room it wants for turning on the spot
  double cell = 0.05;          // m: the obstacle cells' size
  double gain = 0.02;          // m more room a move must give to be worth making
};

struct Move
{
  bool straight = true;        // along the heading; else a turn on the spot
  double amount = 0.0;         // m (+ ahead) or rad (+ to the left)
  double room = 0.0;           // m: turn room at its end (straight) or clearance (turn)
};

/// Signed distance from the outline (robot frame) at `pose` to the nearest
/// obstacle: negative when one is inside it. Large when there is none.
double outline_clearance(const std::vector<Point> & outline, const Pose2D & pose,
                         const std::vector<Point> & obstacles, double cell);

/// Room to turn on the spot all the way round at (x, y): distance to the
/// nearest obstacle less the outline's reach from the robot's origin.
double turn_room(const std::vector<Point> & outline, double x, double y,
                 const std::vector<Point> & obstacles, double cell);

/// The move to make from `pose`, or none if no move gives more room.
std::optional<Move> choose_move(const std::vector<Point> & outline, const Pose2D & pose,
                                const std::vector<Point> & obstacles,
                                const UnwedgeConfig & cfg = {});

/// The pose `move` ends at from `pose`.
Pose2D after(const Pose2D & pose, const Move & move);

}  // namespace rover_traverse
