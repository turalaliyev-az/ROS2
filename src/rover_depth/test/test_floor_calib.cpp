#include <gtest/gtest.h>

#include <cmath>

#include "rover_depth/floor_calib.hpp"
#include "scene.hpp"

using rover_depth::FloorCalibConfig;
using rover_depth::fit_floor;
using rover_depth::lie::Vec3;

namespace
{
constexpr double kDeg = M_PI / 180.0;
// As mounted on the rover: 0.246 m ahead of the centre, 0.205 m up, level (URDF).
const scene::SE3 kNominal = scene::camera_pose(0.246, 0.0175, 0.205, 0.0, 0.0);
}  // namespace

TEST(FloorCalib, FindsTheCamerasRealTiltAndHeight)
{
  scene::Camera cam;
  cam.pose = scene::camera_pose(0.246, 0.0175, 0.215, 3.0 * kDeg, 1.5 * kDeg);
  cam.noise = 0.003;
  const auto pts = scene::render({scene::floor_until(10.0)}, cam);
  const auto fit = fit_floor(pts, kNominal, FloorCalibConfig{});
  ASSERT_TRUE(fit.ok) << fit.why;
  EXPECT_NEAR(fit.pitch, 3.0 * kDeg, 0.1 * kDeg);
  EXPECT_NEAR(fit.roll, 1.5 * kDeg, 0.1 * kDeg);
  EXPECT_NEAR(fit.dz, 0.010, 0.002);
  // Through the corrected pose the floor is flat: every point within noise of z = 0.
  double worst = 0.0;
  for (const Vec3 & p : pts) {
    worst = std::max(worst, std::abs((fit.T * p).z()));
  }
  EXPECT_LT(worst, 0.02);
  // Uncorrected, the same floor was off by several centimetres far out.
  double before = 0.0;
  for (const Vec3 & p : pts) {
    before = std::max(before, std::abs((kNominal * p).z()));
  }
  EXPECT_GT(before, 0.08);
}

TEST(FloorCalib, ABoardOnTheFloorIsNotTheFloor)
{
  scene::Camera cam;
  cam.pose = scene::camera_pose(0.246, 0.0175, 0.205, 2.0 * kDeg, -1.0 * kDeg);
  cam.noise = 0.002;
  // A 4 cm board filling the middle of the view, 1.0-1.8 m ahead.
  const auto pts = scene::render({scene::floor_until(10.0),
      scene::Box{Vec3(1.0, -0.6, 0.0), Vec3(1.8, 0.6, 0.04)}}, cam);
  const auto fit = fit_floor(pts, kNominal, FloorCalibConfig{});
  ASSERT_TRUE(fit.ok) << fit.why;
  EXPECT_NEAR(fit.pitch, 2.0 * kDeg, 0.15 * kDeg);
  EXPECT_NEAR(fit.roll, -1.0 * kDeg, 0.15 * kDeg);
  EXPECT_NEAR(fit.dz, 0.0, 0.003);
}

TEST(FloorCalib, RefusesWithoutAFloorInView)
{
  scene::Camera cam;
  cam.pose = kNominal;
  // Up against a wall 0.4 m ahead: the camera sees nothing else.
  const auto pts = scene::render({scene::Box{Vec3(0.65, -3, -1), Vec3(0.75, 3, 3)}}, cam);
  const auto fit = fit_floor(pts, kNominal, FloorCalibConfig{});
  EXPECT_FALSE(fit.ok);
}

TEST(FloorCalib, RefusesACameraKnockedFarOff)
{
  scene::Camera cam;
  cam.pose = scene::camera_pose(0.246, 0.0175, 0.205, 15.0 * kDeg, 0.0);
  const auto pts = scene::render({scene::floor_until(10.0)}, cam);
  FloorCalibConfig cfg;
  cfg.band = 0.5;   // let it see the floor at all
  const auto fit = fit_floor(pts, kNominal, cfg);
  EXPECT_FALSE(fit.ok);
}
