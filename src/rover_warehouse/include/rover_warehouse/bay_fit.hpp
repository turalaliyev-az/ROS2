// Finding the I/O bay in a lidar scan, in the rover's own frame. No ROS here.
//
// The bay is two guide walls with the aisle's fence across their far end.
// Lines fitted to the guides give the bay's heading and its centre line; the
// fence gives the position along it. All measured relative to the rover, so
// its precision is the lidar's (a centimetre or so), not the localisation's
// (AMCL, ~10 cm): what the stacker's forks need. The expected pose (from the
// map, through AMCL) only says roughly where to look: a coarse search first
// finds the two parallel guides 2 x guide_y apart and the fence across them
// within search_offset / search_angle of it, then the fits.
#pragma once

#include <string>
#include <vector>

namespace rover_warehouse
{

struct Point2
{
  double x = 0.0;
  double y = 0.0;
};

struct Pose2
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// In the bay's frame: origin where the rover's centre is when docked, x into
// the bay (towards the fence), y to the left.
struct BayGeometry
{
  double guide_y = 0.425;      // the guides' inner faces at +-guide_y
  double guide_from = -0.40;   // the guides run from here ...
  double guide_to = 0.43;      // ... to the fence, whose face is at x = guide_to
  double tolerance = 0.12;     // m: how far from where they should be points may lie
  int min_points = 8;          // per line
  double max_rms = 0.02;       // m: a fitted line's scatter
  double max_skew = 0.06;      // rad: the guides' directions may differ this much
  double width_tolerance = 0.05;
  double search_offset = 0.30;   // m: how far off (across, along) the expected pose may be
  double search_angle = 0.20;    // rad
};

struct BayFit
{
  bool ok = false;
  bool longitudinal = false;   // the fence was seen (else x along the bay is the expected one)
  Pose2 dock;                  // the docked pose, in the frame the points are in
  int left = 0, right = 0, front = 0;
  double rms = 0.0;
  std::string why;
};

Pose2 compose(const Pose2 & a, const Pose2 & b);
Pose2 inverse(const Pose2 & a);

BayFit fit_bay(const std::vector<Point2> & points, const Pose2 & expected, const BayGeometry & g);

}  // namespace rover_warehouse
