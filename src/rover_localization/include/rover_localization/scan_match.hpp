// Where the scan fits the map best, near where AMCL puts the robot (no ROS).
//
// AMCL's laser model is broad (sigma_hit 0.2 m) so that it survives things
// the map lacks; with many of them (a hall where furniture was brought in)
// it settles 20-60 cm off and does not come back on its own. This matcher is
// sharp instead: a scan point counts only within a few cm of a wall, so
// points on new things count for no pose at all and cannot pull the fit,
// while the walls that are still where the map has them place the robot to
// a few cm. A fit is trusted only when it is good and pinned down: moving
// it a little in any direction or turning it makes it clearly worse (in a
// long corridor nothing pins it along the corridor, so it is not trusted).
#pragma once

#include <vector>

#include "rover_localization/field.hpp"

namespace rover_localization
{

struct MatchConfig
{
  double window_xy = 0.40;     // m searched around the hint, each way
  double step_xy = 0.04;
  double window_yaw = 0.14;    // rad (8 deg)
  double step_yaw = 0.0175;    // rad (1 deg)
  double fine_step_xy = 0.01;
  double fine_step_yaw = 0.0035;
  double hit_dist = 0.08;      // m: a point this close to a wall is on it
  double min_hit_ratio = 0.35; // share of the points on walls for a trusted fit
  int min_hits = 40;
  double probe_xy = 0.10;      // m: the fit must get worse moved this far...
  double probe_yaw = 0.035;    // rad: ...or turned this far (2 deg)
  // ...by this share of its score, in every direction: 10 cm off a wall a
  // point keeps 0.14 of its likelihood, so 0.12 is about 1 point in 7
  // facing that way. Along a corridor nothing does (~0).
  double min_drop = 0.12;
};

struct MatchResult
{
  Pose2 pose;                  // the robot's base where the scan fits best
  double score = 0.0;          // mean likelihood of the points there
  double hint_score = 0.0;     // ...and at the hint
  double hit_ratio = 0.0;      // share of points on walls there
  double hint_hit_ratio = 0.0; // ...and at the hint
  int hits = 0;
  int points = 0;
  double weakest_drop = 0.0;   // smallest relative drop over the probes
  bool on_edge = false;        // best at the window's edge: may lie beyond it
  bool trusted = false;
};

/// Mean likelihood of `points` (robot frame) with the robot at `pose`.
double fit_score(const LikelihoodField & field, const std::vector<Point2> & points,
                 const Pose2 & pose);

/// Share of `points` within hit_dist of a wall with the robot at `pose`.
double hit_ratio(const LikelihoodField & field, const std::vector<Point2> & points,
                 const Pose2 & pose, double hit_dist, int * hits = nullptr);

/// Search around `hint` (coarse, then fine) and judge the best fit.
MatchResult match_scan(const LikelihoodField & field, const std::vector<Point2> & points,
                       const Pose2 & hint, const MatchConfig & cfg);

}  // namespace rover_localization
