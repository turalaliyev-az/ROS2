// The depth camera's true pose on the robot, measured from the floor it sees.
//
// The URDF says where the camera is; real mounts tilt a little, and the robot
// pitches when it brakes or carries a load. A 1 deg pitch moves the floor
// 3.5 cm up or down at 2 m: the reason the costmaps had to ignore everything
// below 6 cm. Here every frame's floor points correct the camera's roll,
// pitch and height (the three things a floor can tell; yaw and x/y it
// cannot), so the floor is flat to about a centimetre and real low steps and
// drops stand out.
//
// The estimate is a small optimisation on SO(3) x R: RANSAC picks the floor
// among the points near it (a box on the floor is not the floor), then
// Gauss-Newton refines R <- exp(w^) R, w = (wx, wy, 0) in the robot's frame,
// rotating about the camera's own centre, plus a height step. No ROS here.
#pragma once

#include <cmath>
#include <string>
#include <vector>

#include "rover_depth/lie.hpp"

namespace rover_depth
{

struct FloorCalibConfig
{
  double band = 0.08;         // m: floor candidates are this close to the floor (current guess)
  double min_range = 0.35;    // m: horizontal distance from the camera
  double max_range = 2.5;
  int min_points = 200;
  double inlier = 0.015;      // m: RANSAC
  double huber = 0.01;        // m: robust weight from here on
  int ransac_trials = 60;
  int iterations = 10;
  double max_angle = 0.15;    // rad: a larger correction is refused (camera knocked, no floor)
  double max_height = 0.05;   // m
  double max_rms = 0.012;     // m: the floor's points about the fitted floor
};

struct FloorFit
{
  bool ok = false;
  lie::SE3 T;                 // corrected base <- camera
  double roll = 0.0;          // rad: the correction, in the robot's frame
  double pitch = 0.0;         // rad: positive = the camera looks further down than thought
  double dz = 0.0;            // m: the camera is this much higher than thought
  double rms = 0.0;
  int inliers = 0;
  std::string why;
};

// camera_points: in the camera's (optical) frame; guess: base <- camera.
FloorFit fit_floor(
  const std::vector<lie::Vec3> & camera_points, const lie::SE3 & guess,
  const FloorCalibConfig & cfg, unsigned seed = 1);

// The correction (roll, pitch, dz) as a pose change applied to `nominal`.
lie::SE3 apply_correction(const lie::SE3 & nominal, double roll, double pitch, double dz);

// Whether one frame's floor may be used for that frame, against the running
// estimate; both are corrections (roll, pitch, dz) to the nominal pose. The
// body pitches: when it brakes, and when a wheel rolls over a cable cover or
// a threshold (2 cm over the 0.41 m wheelbase is 2.8 deg, the camera up to
// 2 cm higher). Up to 2026-12-09 the limit was 1.7 deg and 1.5 cm: crossing a
// 1.5 cm cable cover (2.1 deg) kept the stale estimate, the floor ahead came
// out 2-3 cm high, an obstacle, and the robot stopped for good. A ramp's
// floor (5 deg and more) or a board taken for the floor is still refused.
struct FrameGate
{
  double angle = 0.06;    // rad
  double height = 0.03;   // m

  bool agrees(const double (&frame)[3], const double (&estimate)[3]) const
  {
    return std::hypot(frame[0] - estimate[0], frame[1] - estimate[1]) < angle &&
           std::abs(frame[2] - estimate[2]) < height;
  }
};

}  // namespace rover_depth
