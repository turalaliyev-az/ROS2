#include <gtest/gtest.h>

#include <cmath>

#include "rover_depth/floor_calib.hpp"
#include "scene.hpp"

using rover_depth::FloorCalibConfig;
using rover_depth::fit_floor;
using rover_depth::FloorTracker;
using rover_depth::FrameGate;
using rover_depth::MountCheck;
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

// Every fit used to start from the running estimate with limits of its own, so a
// mount that gives way slowly was followed past them, step by small step (here to
// 11.6 deg; on 2026-12-23 the robot itself had "learned" 10.3 deg).
TEST(FloorTracker, TheEstimateDoesNotWalkPastTheLimits)
{
  const FloorCalibConfig cfg;
  FloorTracker tracker(cfg, FrameGate{});
  scene::Camera cam;
  cam.noise = 0.003;
  for (int i = 0; i <= 650; ++i) {   // 12 deg in the end
    cam.pose = scene::camera_pose(0.246, 0.0175, 0.205, 0.0, std::min(i, 600) * 0.02 * kDeg);
    tracker.update(
      scene::render({scene::floor_until(10.0)}, cam, static_cast<unsigned>(i + 1)), kNominal);
    ASSERT_LE(std::hypot(tracker.roll(), tracker.pitch()), cfg.max_angle) << "frame " << i;
    ASSERT_LE(std::abs(tracker.dz()), cfg.max_height) << "frame " << i;
  }
  EXPECT_FALSE(tracker.ok());
  EXPECT_NE(tracker.why().find("tilted too far"), std::string::npos) << tracker.why();
}

TEST(FloorTracker, FollowsASmallMountErrorAndKeepsItWithoutAFloor)
{
  FloorTracker tracker(FloorCalibConfig{}, FrameGate{});
  scene::Camera cam;
  cam.pose = scene::camera_pose(0.246, 0.0175, 0.215, 2.0 * kDeg, 0.0);
  cam.noise = 0.003;
  const auto pts = scene::render({scene::floor_until(10.0)}, cam);
  for (int i = 0; i < 30; ++i) {
    tracker.update(pts, kNominal);
  }
  EXPECT_TRUE(tracker.ok()) << tracker.why();
  EXPECT_EQ(tracker.frames(), 30);
  EXPECT_NEAR(tracker.pitch(), 2.0 * kDeg, 0.1 * kDeg);
  EXPECT_NEAR(tracker.dz(), 0.010, 0.002);
  const auto kept = tracker.update({}, kNominal);
  EXPECT_FALSE(tracker.ok());
  EXPECT_NEAR(kept.t.z(), 0.215, 0.002);
}

// The profile said 20.5 cm, the camera was 27.7 cm up (2026-12-23).
TEST(MountCheck, MeasuresACameraFarFromItsProfile)
{
  FloorTracker tracker(FloorCalibConfig{}, FrameGate{});
  MountCheck mount;
  MountCheck::Result found;
  scene::Camera cam;
  cam.pose = scene::camera_pose(0.246, 0.0175, 0.277, 0.6 * kDeg, 0.0);
  cam.noise = 0.004;
  // Legs and a box ahead, as in the hall.
  const std::vector<scene::Box> hall = {scene::floor_until(10.0),
    scene::Box{Vec3(1.2, -0.3, 0), Vec3(1.35, -0.15, 1.5)},
    scene::Box{Vec3(1.6, 0.2, 0), Vec3(2.0, 0.6, 0.12)}};
  for (int i = 0; i < 12; ++i) {
    EXPECT_FALSE(mount.found(found));
    const auto pts = scene::render(hall, cam, static_cast<unsigned>(i + 1));
    tracker.update(pts, kNominal);
    EXPECT_FALSE(tracker.ok());
    mount.update(pts, kNominal);
  }
  ASSERT_TRUE(mount.found(found));
  EXPECT_NEAR(found.height, 0.277, 0.004);
  EXPECT_NEAR(found.pitch, 0.6 * kDeg, 0.3 * kDeg);
  mount.reset();
  EXPECT_FALSE(mount.found(found));
}

TEST(MountCheck, SaysNothingOfACameraInItsPlaceOrWithoutAFloor)
{
  MountCheck mount;
  MountCheck::Result found;
  scene::Camera cam;
  cam.pose = scene::camera_pose(0.246, 0.0175, 0.215, 1.0 * kDeg, 0.0);
  cam.noise = 0.003;
  const auto floor = scene::render({scene::floor_until(10.0)}, cam);
  for (int i = 0; i < 20; ++i) {
    mount.update(floor, kNominal);
  }
  EXPECT_FALSE(mount.found(found));
  mount.reset();
  // Someone right in front: no floor at all.
  const auto wall = scene::render({scene::Box{Vec3(0.7, -3, 0), Vec3(0.8, 3, 2)}}, cam);
  for (int i = 0; i < 20; ++i) {
    mount.update(wall, kNominal);
  }
  EXPECT_FALSE(mount.found(found));
}
