#include <gtest/gtest.h>

#include <cmath>

#include "rover_depth/floor_calib.hpp"
#include "rover_depth/lie.hpp"
#include "rover_depth/terrain.hpp"
#include "scene.hpp"

using rover_depth::analyse;
using rover_depth::Stairs;
using rover_depth::TerrainConfig;
using rover_depth::TerrainResult;
using rover_depth::lie::Vec3;
using scene::Box;

namespace
{

// The rover's camera (already calibrated: its pose is known), seeing `boxes`.
scene::Camera rover_camera(double noise = 0.002)
{
  scene::Camera cam;
  cam.pose = scene::camera_pose(0.246, 0.0175, 0.205, 0.0, 0.0);
  cam.noise = noise;
  return cam;
}

TerrainResult look(const std::vector<Box> & boxes, TerrainConfig cfg = {}, double noise = 0.002)
{
  const scene::Camera cam = rover_camera(noise);
  return analyse(scene::render_image(boxes, cam), cam.pose, cfg);
}

// An aircraft hangar's epoxy floor (where the rover works): a mirror beyond
// about a metre, a workbench and the far walls standing on it.
std::vector<Box> hangar(double floor_end = 30.0)
{
  return {scene::floor_until(floor_end), Box{Vec3(3.0, -0.6, 0.0), Vec3(3.6, 0.6, 0.9)},
    Box{Vec3(2.2, -1.8, 0.0), Vec3(2.8, -1.2, 1.1)}, Box{Vec3(12, -20, 0), Vec3(12.5, 20, 8)},
    Box{Vec3(-5, 6, 0), Vec3(20, 6.5, 8)}, Box{Vec3(-5, -6.5, 0), Vec3(20, -6, 8)}};
}

bool any_obstacle_beyond(const TerrainResult & r, double x)
{
  for (const Vec3 & p : r.obstacles) {
    if (p.x() > x) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(Terrain, AFlatFloorIsClear)
{
  const auto r = look({scene::floor_until(10.0)});
  EXPECT_TRUE(r.obstacles.empty());
  EXPECT_TRUE(r.drops.empty());
  EXPECT_FALSE(std::isfinite(r.report.drop_dist));
  EXPECT_FALSE(std::isfinite(r.report.obstacle_dist));
  EXPECT_FALSE(std::isfinite(r.report.threshold_dist));
  EXPECT_EQ(r.report.stairs, Stairs::None);
  EXPECT_GT(r.report.floor_points, 1000);
}

TEST(Terrain, ADropIsAnEdgeTheRobotMustStopShortOf)
{
  // The floor ends 1.2 m ahead; 60 cm below, the lower floor.
  const auto r = look({scene::floor_until(1.2), Box{Vec3(1.2, -5, -1.0), Vec3(10, 5, -0.6)}});
  ASSERT_TRUE(std::isfinite(r.report.drop_dist));
  EXPECT_GE(r.report.drop_x, 1.2 - 0.01);   // just past the edge, never before it
  EXPECT_LT(r.report.drop_x, 1.4);
  EXPECT_NEAR(r.report.drop_depth, 0.6, 0.03);
  EXPECT_TRUE(r.report.drop_seen);
  // The edge reaches the costmaps as drop marks across the way.
  int marks = 0;
  for (const Vec3 & p : r.drops) {
    if (std::abs(p.z() - 0.10) < 1e-9 && std::abs(p.y()) < 0.4) {
      ++marks;
    }
  }
  EXPECT_GT(marks, 20);
}

TEST(Terrain, StairsDownFromARobotThisLowAreMissingFloor)
{
  // 17 cm steps, 28 cm treads: from 20 cm up every tread is hidden behind the
  // nosing before it. The camera sees the floor end and nothing beyond. It
  // trusts that within no_return_range (0.8 m from the camera, about 0.7 m
  // ahead of the robot's front): enough to stop from its 0.5 m/s.
  std::vector<Box> boxes{scene::floor_until(0.9)};
  for (int k = 0; k < 6; ++k) {
    const double x = 0.9 + 0.28 * k;
    boxes.push_back(Box{Vec3(x, -5, -2.0), Vec3(x + 0.28, 5, -0.17 * (k + 1))});
  }
  const auto r = look(boxes);
  ASSERT_TRUE(std::isfinite(r.report.drop_dist));
  EXPECT_GE(r.report.drop_x, 0.9 - 0.01);
  EXPECT_LT(r.report.drop_x, 1.0);
  EXPECT_FALSE(r.report.drop_seen);
  // Without that rule, it would not know.
  TerrainConfig blind;
  blind.no_return_is_drop = false;
  EXPECT_FALSE(std::isfinite(look(boxes, blind).report.drop_dist));
}

TEST(Terrain, WideStepsDownAreStairsDown)
{
  // A stepped platform: 12 cm steps, 80 cm treads: two levels in sight.
  std::vector<Box> boxes{scene::floor_until(1.0)};
  for (int k = 0; k < 3; ++k) {
    const double x = 1.0 + 0.8 * k;
    boxes.push_back(Box{Vec3(x, -5, -2.0), Vec3(x + 0.8, 5, -0.12 * (k + 1))});
  }
  const auto r = look(boxes);
  EXPECT_EQ(r.report.stairs, Stairs::Down);
  EXPECT_GE(r.report.stairs_steps, 2);
  EXPECT_NEAR(r.report.stairs_rise, 0.12, 0.03);
}

TEST(Terrain, StairsUp)
{
  std::vector<Box> boxes{scene::floor_until(10.0)};
  for (int k = 0; k < 5; ++k) {
    const double x = 1.2 + 0.28 * k;
    boxes.push_back(Box{Vec3(x, -0.9, 0.0), Vec3(4.0, 0.9, 0.17 * (k + 1))});
  }
  const auto r = look(boxes);
  EXPECT_EQ(r.report.stairs, Stairs::Up);
  EXPECT_GE(r.report.stairs_steps, 2);
  EXPECT_NEAR(r.report.stairs_rise, 0.17, 0.03);
  EXPECT_NEAR(r.report.stairs_dist, 1.2, 0.05);
}

TEST(Terrain, ALowThresholdIsRolledOverAStepIsNot)
{
  // A cable cover 1.8 cm high: rolled over, reported, not an obstacle.
  auto r = look({scene::floor_until(10.0), Box{Vec3(1.0, -1, 0), Vec3(1.1, 1, 0.018)}}, {}, 0.001);
  EXPECT_TRUE(r.obstacles.empty());
  ASSERT_TRUE(std::isfinite(r.report.threshold_dist));
  EXPECT_NEAR(r.report.threshold_height, 0.018, 0.004);
  // A step 8 cm high is an obstacle.
  r = look({scene::floor_until(10.0), Box{Vec3(1.0, -1, 0), Vec3(1.3, 1, 0.08)}});
  ASSERT_TRUE(std::isfinite(r.report.obstacle_dist));
  EXPECT_NEAR(r.report.obstacle_dist, 1.0, 0.05);
  EXPECT_NEAR(r.report.obstacle_height, 0.08, 0.01);
  EXPECT_EQ(r.report.stairs, Stairs::None);
}

TEST(Terrain, UnderATableIfTheRobotIsLowEnough)
{
  // A table top 72-75 cm up, 1.0-1.8 m ahead, legs at its corners.
  std::vector<Box> boxes{scene::floor_until(10.0), Box{Vec3(1.0, -0.6, 0.72), Vec3(1.8, 0.6, 0.75)}};
  for (double x : {1.0, 1.76}) {
    for (double y : {-0.6, 0.56}) {
      boxes.push_back(Box{Vec3(x, y, 0.0), Vec3(x + 0.04, y + 0.04, 0.72)});
    }
  }
  TerrainConfig low;
  low.robot_height = 0.60;
  auto r = look(boxes, low);
  EXPECT_NEAR(r.report.overhead, 0.72, 0.01);   // it passes under, and says how high
  int in_the_way = 0;                           // between the legs, under the top
  for (const Vec3 & p : r.obstacles) {
    in_the_way += std::abs(p.y()) < 0.4 && p.x() > 1.05 ? 1 : 0;
  }
  EXPECT_EQ(in_the_way, 0);
  EXPECT_TRUE(r.report.opening_fits);
  EXPECT_TRUE(any_obstacle_beyond(r, 0.9));     // the legs are

  TerrainConfig tall;
  tall.robot_height = 0.90;
  r = look(boxes, tall);
  EXPECT_FALSE(std::isfinite(r.report.overhead));
  bool top_blocks = false;
  for (const Vec3 & p : r.obstacles) {
    top_blocks = top_blocks || (std::abs(p.y()) < 0.3 && p.z() > 0.7);
  }
  EXPECT_TRUE(top_blocks);                      // the table top is in its way
}

TEST(Terrain, ADoorwayIsMeasuredAgainstTheRobotsWidth)
{
  // A wall 1.5 m ahead with a door in it.
  auto wall_with_door = [](double width) {
      const double h = width / 2.0;
      return std::vector<Box>{scene::floor_until(10.0),
        Box{Vec3(1.5, -4, 0), Vec3(1.6, -h, 2.0)}, Box{Vec3(1.5, h, 0), Vec3(1.6, 4, 2.0)}};
    };
  TerrainConfig cfg;   // 0.75 m wide + 2 cm a side: needs 0.79 m
  auto r = look(wall_with_door(0.84), cfg);
  ASSERT_TRUE(std::isfinite(r.report.opening));
  EXPECT_NEAR(r.report.opening, 0.84, 0.03);
  EXPECT_NEAR(r.report.opening_x, 1.55, 0.06);
  EXPECT_TRUE(r.report.opening_fits);

  r = look(wall_with_door(0.70), cfg);
  ASSERT_TRUE(std::isfinite(r.report.opening));
  EXPECT_NEAR(r.report.opening, 0.70, 0.03);
  EXPECT_FALSE(r.report.opening_fits);
}

TEST(Terrain, DepthNoiseAloneIsNotAnObstacle)
{
  // A noisy camera (4 mm in depth) on a flat floor: no phantom obstacles or drops.
  const auto r = look({scene::floor_until(10.0)}, {}, 0.004);
  EXPECT_FALSE(std::isfinite(r.report.drop_dist));
  EXPECT_FALSE(std::isfinite(r.report.obstacle_dist));
}

TEST(Terrain, AGlossyFloorsReflectionsAreNotDrops)
{
  scene::Camera cam = rover_camera();
  cam.mirror_from = 1.0;
  cam.mirror_dropout = 0.3;
  const auto img = scene::render_image(hangar(), cam);
  const auto r = analyse(img, cam.pose, TerrainConfig{});
  EXPECT_GT(r.report.reflection_points, 200);
  EXPECT_FALSE(std::isfinite(r.report.drop_dist)) << "a false drop at " << r.report.drop_dist;
  // Without the mirror check the same image is full of drops.
  TerrainConfig naive;
  naive.reject_reflections = false;
  EXPECT_TRUE(std::isfinite(analyse(img, cam.pose, naive).report.drop_dist));
}

TEST(Terrain, AnEdgeIsStillAnEdgeOnAGlossyFloor)
{
  scene::Camera cam = rover_camera();
  cam.mirror_from = 1.0;
  cam.mirror_dropout = 0.3;
  auto boxes = hangar(0.9);   // the floor ends 0.9 m ahead; nothing below for 4 m
  const auto r = analyse(scene::render_image(boxes, cam), cam.pose, TerrainConfig{});
  ASSERT_TRUE(std::isfinite(r.report.drop_dist));
  EXPECT_GE(r.report.drop_x, 0.89);
  EXPECT_LT(r.report.drop_x, 1.0);
}

TEST(Terrain, TheStereoBandIsNotADrop)
{
  scene::Camera cam = rover_camera();
  cam.stereo_band = true;
  const auto img = scene::render_image({scene::floor_until(10.0)}, cam);
  EXPECT_FALSE(std::isfinite(analyse(img, cam.pose, TerrainConfig{}).report.drop_dist));
  TerrainConfig unaware;
  unaware.stereo_baseline = 0.0;
  EXPECT_TRUE(std::isfinite(analyse(img, cam.pose, unaware).report.drop_dist));
}

TEST(DropVote, AnEdgeHoldsStillAFlickerDoesNot)
{
  rover_depth::DropVote vote;   // 2 of the last 3 frames, in the odometry frame
  const Vec3 edge(3.0, 1.0, 0.1), glint(4.0, -1.0, 0.1);
  EXPECT_EQ(vote.update({edge, glint}), (std::vector<bool>{false, false}));   // once: not yet
  EXPECT_EQ(vote.update({Vec3(3.02, 1.01, 0.1)}), (std::vector<bool>{true}));  // again, 2 cm on
  EXPECT_EQ(vote.update({edge}), (std::vector<bool>{true}));
  // The glint again, but its last time has left the window: alone, not confirmed.
  EXPECT_EQ(vote.update({edge, glint}), (std::vector<bool>{true, false}));
}

TEST(ObstacleMemory, RemembersWhatSlippedOutOfSightUntilSeenAgain)
{
  rover_depth::ObstacleMemory memory;
  const rover_depth::lie::SE3 at_start;   // the robot at the origin of the fixed frame
  bool camera_sees = true;
  auto visible = [&](const Vec3 &) {return camera_sees;};
  const std::vector<Vec3> box{Vec3(0.6, 0.0, 0.2), Vec3(0.6, 0.1, 0.2)};
  EXPECT_TRUE(memory.update(0.0, box, visible, at_start).empty());   // seen: nothing extra
  camera_sees = false;                                                 // too near now
  auto kept = memory.update(0.5, {}, visible, at_start);
  ASSERT_EQ(kept.size(), 2u);
  EXPECT_NEAR(kept[0].z(), 0.2, 1e-9);
  // Seen again, and gone: forgotten.
  camera_sees = true;
  EXPECT_TRUE(memory.update(1.0, {}, visible, at_start).empty());
  EXPECT_EQ(memory.size(), 0u);
}

TEST(ObstacleMemory, NeverInsideTheRobotNorFarNorOld)
{
  rover_depth::ObstacleMemory memory;
  auto blind = [](const Vec3 &) {return false;};
  rover_depth::lie::SE3 robot;
  memory.update(0.0, {Vec3(0.6, 0.0, 0.2), Vec3(0.2, 0.0, 0.2), Vec3(3.0, 0.0, 0.2)}, blind, robot);
  auto kept = memory.update(0.1, {}, blind, robot);
  ASSERT_EQ(kept.size(), 1u);          // inside the outline and 3 m away: dropped
  EXPECT_NEAR(kept[0].x(), 0.6, 1e-9);
  robot.t = Vec3(0.4, 0.0, 0.0);       // the robot drove on: now the point is inside it
  EXPECT_TRUE(memory.update(0.2, {}, blind, robot).empty());
  memory.update(0.3, {Vec3(1.0, 0.5, 0.2)}, blind, robot);
  EXPECT_TRUE(memory.update(100.0, {}, blind, robot).empty());   // a minute on: forgotten
}

TEST(ObstacleMemory, ABoxUnderTheLidarStaysInFrontAsTheRobotDrivesUpToIt)
{
  // The 2026-12-09 case: a 25 cm box 0.9 m ahead of the robot's centre. The
  // robot drives up to it; from ~0.3 m off the camera the box is gone from
  // the image, but stays in front of the robot until it is seen to be gone.
  const std::vector<Box> scene_boxes{scene::floor_until(10.0),
    Box{Vec3(0.9, -0.25, 0.0), Vec3(1.2, 0.25, 0.25)}};
  rover_depth::ObstacleMemory memory;
  const scene::Camera cam0 = rover_camera();
  for (const double x : {0.0, 0.1, 0.2, 0.3, 0.4}) {
    rover_depth::lie::SE3 odom_base;
    odom_base.t = Vec3(x, 0.0, 0.0);
    scene::Camera cam = cam0;
    cam.pose = odom_base * cam0.pose;   // the camera in the fixed frame
    const auto img = scene::render_image(scene_boxes, cam);
    const auto res = analyse(img, cam0.pose, TerrainConfig{});
    std::vector<Vec3> seen;
    for (const Vec3 & p : res.obstacles) {
      seen.push_back(odom_base * p);
    }
    const auto T_cf = cam.pose.inverse();
    const auto kept = memory.update(x, seen, [&](const Vec3 & p) {
          return rover_depth::in_view(img, T_cf, p, 0.3);
        }, odom_base);
    // Whatever the camera still sees of it, the box's front stays covered:
    // something within 10 cm of x = 0.9, in front of the robot.
    double nearest = 1e9;
    for (const Vec3 & p : seen) {nearest = std::min(nearest, p.x());}
    for (const Vec3 & p : kept) {nearest = std::min(nearest, p.x());}
    EXPECT_LT(nearest, 1.0) << "robot at " << x;
    if (x >= 0.4) {
      EXPECT_FALSE(kept.empty());   // by now from memory
    }
  }
}

TEST(ObstacleMemory, LowPointsAreNotRemembered)
{
  // 2-3 cm "obstacles" are what a pitching body makes of a flat floor; held
  // in memory where the camera cannot see them again, they locked the robot.
  rover_depth::ObstacleMemory memory;
  auto blind = [](const Vec3 &) {return false;};
  const rover_depth::lie::SE3 robot;
  memory.update(0.0, {Vec3(0.6, 0.0, 0.025), Vec3(0.6, 0.2, 0.15)}, blind, robot);
  const auto kept = memory.update(0.1, {}, blind, robot);
  ASSERT_EQ(kept.size(), 1u);
  EXPECT_NEAR(kept[0].z(), 0.15, 1e-9);
}

TEST(FrameFloor, ACableCoverUnderTheWheelsIsNotAnObstacleAhead)
{
  // The 2026-12-09 simulation case: the rear wheels on a 1.5 cm cable cover,
  // the front ones on the floor: the body pitches nose down by
  // atan(0.015 / 0.41) = 2.1 deg about the front axle (x = 0.205).
  const double kDeg = M_PI / 180.0;
  const double th = std::atan2(0.015, 0.41);
  const double dx = 0.246 - 0.205, dz = 0.205;
  scene::Camera cam = rover_camera();
  const scene::Camera level = cam;
  cam.pose = scene::camera_pose(0.205 + dx * std::cos(th) + dz * std::sin(th), 0.0175,
      -dx * std::sin(th) + dz * std::cos(th), th, 0.0);
  const auto img = scene::render_image({scene::floor_until(10.0)}, cam);

  // Through the level (running) estimate the flat floor ahead rises: obstacles.
  EXPECT_FALSE(analyse(img, level.pose, TerrainConfig{}).obstacles.empty());

  // This frame's own floor gives the pitch back, and nothing stands ahead.
  const auto fit = rover_depth::fit_floor(rover_depth::image_points(img, 2, 0.3, 4.0),
      level.pose, rover_depth::FloorCalibConfig{});
  ASSERT_TRUE(fit.ok) << fit.why;
  EXPECT_NEAR(fit.pitch, th, 0.2 * kDeg);
  EXPECT_TRUE(analyse(img, fit.T, TerrainConfig{}).obstacles.empty());

  // The node uses this frame's floor only through the gate: wide enough now,
  // the old limits (1.7 deg, 1.5 cm) refused it.
  const rover_depth::lie::Vec3 w =
    rover_depth::lie::so3_log(fit.T.R * level.pose.R.transpose());
  const double frame[3] = {w.x(), w.y(), fit.T.t.z() - level.pose.t.z()};
  const double estimate[3] = {0.0, 0.0, 0.0};
  EXPECT_TRUE(rover_depth::FrameGate{}.agrees(frame, estimate));
  EXPECT_FALSE((rover_depth::FrameGate{0.03, 0.015}.agrees(frame, estimate)));
  // A 5 deg ramp taken for the floor stays refused.
  const double ramp[3] = {0.0, 5.0 * kDeg, 0.0};
  EXPECT_FALSE(rover_depth::FrameGate{}.agrees(ramp, estimate));
}
