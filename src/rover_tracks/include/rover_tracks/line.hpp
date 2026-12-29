// The geometry of a driven way: a line of points, and the corridor round it.
//
// The corridor is everything within `left` of the line on its left side and
// within `right` on its right side (seen along the line), with round ends. Its
// edges are the virtual borders: corridor_layer paints everything beyond them
// as an obstacle, so no planned path leaves it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace rover_tracks
{

struct Point
{
  double x = 0.0;
  double y = 0.0;
};

struct Pose
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

using Line = std::vector<Point>;

double distance(const Point & a, const Point & b);
double length(const Line & line);

/// Fewer points, each one dropped within `tolerance` of the line kept
/// (Douglas-Peucker). Both ends stay.
Line simplified(const Line & line, double tolerance);

struct Nearest
{
  double along = 0.0;      // how far along the line its nearest place to the point is
  double distance = 0.0;   // and how far from it the point is
};
Nearest nearest(const Line & line, const Point & p);

/// What is left of the line from `along` on: never less than its last 0.3 m.
Line rest(const Line & line, double along);

/// Which way the line runs over its first / last `over` metres.
double start_heading(const Line & line, double over = 0.5);
double end_heading(const Line & line, double over = 0.5);

/// The line cut into parts none of which comes back to itself: within `touch`
/// of an earlier place of its own with more than `skip` of the line between
/// (beyond the straight way over). There the corridor would be one with the
/// earlier piece of it, and the planner would leave out all between: a robot
/// sent out and back along one aisle would not go at all. Cut at the farthest
/// point of such a loop, so each part is an ordinary way from A to B.
std::vector<Line> sections(const Line & line, double touch, double skip);

struct Corridor
{
  Line line;
  double left = 1.0;
  double right = 1.0;
};

bool holds(const Corridor & corridor, const Point & p);

struct Raster
{
  double origin_x = 0.0;   // the lower left corner of cell (0, 0)
  double origin_y = 0.0;
  double resolution = 0.05;
  std::size_t width = 0;
  std::size_t height = 0;
};

/// How far from the line the middle of every cell is that the corridor holds
/// (m), row by row from the origin; CLOSED for the others.
constexpr float CLOSED = -1.0F;
std::vector<float> open_cells(const Corridor & corridor, const Raster & raster);

}  // namespace rover_tracks
