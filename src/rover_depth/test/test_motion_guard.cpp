#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "rover_depth/motion_guard.hpp"

using rover_depth::decide;
using rover_depth::DirectionWatch;
using rover_depth::GuardPoint;
using rover_depth::kCamera;
using rover_depth::kLidar;
using rover_depth::MotionGuard;
using rover_depth::parse_footprint;
using rover_depth::Point2;
using rover_depth::Pose2;
using rover_depth::signed_distance;

namespace
{

// The robot as rover_bringup's profile gives it (2026-12-18): axle 17 cm behind
// the platform middle, so the outline reaches 0.45 m ahead and 0.11 m behind.
const char * kFootprint = "[[0.45,0.32],[0.45,-0.32],[-0.11,-0.32],[-0.11,0.32]]";
constexpr double kNose = 0.45, kTail = -0.11, kSide = 0.32;

MotionGuard guard() {return MotionGuard(parse_footprint(kFootprint));}

std::vector<GuardPoint> at(double x, double y, std::uint8_t sensor = kLidar)
{
  return {GuardPoint{x, y, sensor}};
}

}  // namespace

TEST(SignedDistance, NegativeInsidePositiveOutside)
{
  const auto fp = parse_footprint(kFootprint);
  EXPECT_NEAR(signed_distance(fp, 0.0, 0.0), -0.11, 1e-9);   // nearest edge: the tail
  EXPECT_NEAR(signed_distance(fp, 0.55, 0.0), 0.10, 1e-9);
  EXPECT_NEAR(signed_distance(fp, 0.0, -0.40), 0.08, 1e-9);
  EXPECT_NEAR(signed_distance(fp, 0.48, 0.36), 0.05, 1e-9);   // off the corner
}

TEST(MotionGuard, RefusesShapesItCannotWorkWith)
{
  EXPECT_THROW(MotionGuard(parse_footprint("[[1,1],[1,2],[2,2]]")), std::invalid_argument);
  rover_depth::GuardConfig bad;
  bad.decel = 0.0;
  EXPECT_THROW(MotionGuard(parse_footprint(kFootprint), bad), std::invalid_argument);
}

TEST(MotionGuard, ThePathRunsUntilTheRobotCouldStand)
{
  const auto g = guard();
  // 0.3 m/s: 0.35 s at speed, then 1 m/s^2: 0.105 + 0.045 m.
  EXPECT_NEAR(g.path(0.3, 0.0).back().x, 0.15, 1e-9);
  EXPECT_NEAR(g.path(-0.1, 0.0).back().x, -0.04, 1e-9);
  // 0.6 rad/s on the spot: 0.21 + 0.09 rad, nowhere else.
  const Pose2 turn = g.path(0.0, 0.6).back();
  EXPECT_NEAR(turn.th, 0.30, 1e-9);
  EXPECT_NEAR(std::hypot(turn.x, turn.y), 0.0, 1e-12);
  EXPECT_LT(g.path(0.3, -0.5).back().y, 0.0);   // an arc to the right
}

TEST(MotionGuard, StandingStillIsAlwaysAllowed)
{
  EXPECT_TRUE(guard().check(at(kNose + 0.01, 0.0), 0.0, 0.0).ok);
}

TEST(MotionGuard, SomethingAheadStopsForwardOnlyBackingAwayAndTurningStayFree)
{
  const auto g = guard();
  const auto ahead = at(kNose + 0.15, 0.0);   // 15 cm in front of the nose
  const auto fast = g.check(ahead, 0.3, 0.0);   // needs 0.15 m + 0.05 m margin
  EXPECT_FALSE(fast.ok);
  EXPECT_EQ(fast.by, kLidar);
  EXPECT_NEAR(fast.x, kNose + 0.15, 1e-9);
  EXPECT_TRUE(g.check(ahead, 0.1, 0.0).ok);     // 0.04 m on, 0.11 m left
  EXPECT_TRUE(g.check(ahead, -0.1, 0.0).ok);
  EXPECT_TRUE(g.check(ahead, 0.0, 0.6).ok);
  EXPECT_TRUE(g.check(ahead, 0.0, -0.6).ok);
}

TEST(MotionGuard, PressedAgainstSomethingTheRobotCanStillBackAway)
{
  const auto g = guard();
  for (double gap : {0.03, 0.0, -0.02}) {   // just off, touching, a little inside the outline
    const auto p = at(kNose + gap, 0.05);
    EXPECT_FALSE(g.check(p, 0.05, 0.0).ok) << gap;
    EXPECT_TRUE(g.check(p, -0.1, 0.0).ok) << gap;
    // Turning on the spot swings the front corners through it.
    EXPECT_FALSE(g.check(p, 0.0, 0.6).ok) << gap;
  }
}

TEST(MotionGuard, ACornerAtTheSideStopsTurningIntoItOnly)
{
  const auto g = guard();
  // Just right of the front right corner: turning right (clockwise) swings
  // the corner into it; turning left swings it away.
  const auto side = at(kNose - 0.02, -kSide - 0.03);
  EXPECT_FALSE(g.check(side, 0.0, -0.6).ok);
  EXPECT_TRUE(g.check(side, 0.0, 0.6).ok);
  // Driving straight past it keeps the same clearance: allowed both ways.
  EXPECT_TRUE(g.check(side, 0.3, 0.0).ok);
  EXPECT_TRUE(g.check(side, -0.1, 0.0).ok);
}

TEST(MotionGuard, BehindTheRobotOnlyReversingIsStopped)
{
  const auto g = guard();
  const auto behind = at(kTail - 0.06, 0.0);
  EXPECT_FALSE(g.check(behind, -0.1, 0.0).ok);
  EXPECT_TRUE(g.check(behind, 0.3, 0.0).ok);
}

TEST(MotionGuard, TheRobotsOwnPartsDoNotCount)
{
  const auto g = guard();
  // A cable 10 cm inside the outline: in the lidar's view, but it moves with the robot.
  const auto own = at(kNose - 0.10, 0.0);
  EXPECT_TRUE(g.check(own, -0.1, 0.0).ok);
  EXPECT_TRUE(g.check(own, 0.3, 0.0).ok);
  EXPECT_TRUE(std::isinf(g.nearest(own).clearance));
}

TEST(MotionGuard, SaysWhichSensorSawIt)
{
  const auto g = guard();
  std::vector<GuardPoint> both = at(kNose + 0.05, 0.0, kCamera);
  both.push_back({kNose + 0.30, 0.0, kLidar});   // further: not in the way at 0.1 m/s
  EXPECT_EQ(g.check(both, 0.1, 0.0).by, kCamera);
  EXPECT_EQ(g.check(both, 0.3, 0.0).by, kCamera);   // 0.30 is still clear at 0.3 m/s
  both.push_back({kNose + 0.06, 0.1, kLidar});
  const auto v = g.check(both, 0.1, 0.0);
  EXPECT_EQ(v.by, kCamera | kLidar);
  EXPECT_NEAR(v.x, kNose + 0.05, 1e-9);   // the nearest of them
  const auto n = g.nearest(both);
  EXPECT_NEAR(n.clearance, 0.05, 1e-9);
  EXPECT_EQ(n.by, kCamera);
}

TEST(Decide, TurnsAwayWhenOnlyTheForwardPartIsInTheWay)
{
  const auto g = guard();
  const auto ahead = at(kNose + 0.03, 0.0);
  auto d = decide(g, ahead, 0.2, 0.0);
  EXPECT_FALSE(d.verdict.ok);
  EXPECT_EQ(d.v, 0.0);
  EXPECT_EQ(d.w, 0.0);
  d = decide(g, ahead, -0.1, 0.0);   // backing away
  EXPECT_TRUE(d.verdict.ok);
  EXPECT_EQ(d.v, -0.1);
  // Something ahead on the left: driving on hits it, turning left on the
  // spot swings the nose away from it. The arc loses its forward part.
  const auto left = at(kNose + 0.04, 0.25);
  d = decide(g, left, 0.3, 0.2);
  EXPECT_FALSE(d.verdict.ok);
  EXPECT_TRUE(d.trimmed);
  EXPECT_EQ(d.v, 0.0);
  EXPECT_EQ(d.w, 0.2);
}

TEST(Decide, WithTheCameraOutForwardIsRefusedEvenWithNothingSeen)
{
  const auto g = guard();
  const std::vector<GuardPoint> none;
  auto d = decide(g, none, 0.2, 0.0, true);
  EXPECT_FALSE(d.verdict.ok);
  EXPECT_EQ(d.verdict.by, 0);
  EXPECT_EQ(d.v, 0.0);
  d = decide(g, none, -0.1, 0.0, true);
  EXPECT_TRUE(d.verdict.ok);
  d = decide(g, none, 0.0, 0.5, true);
  EXPECT_TRUE(d.verdict.ok);
  EXPECT_EQ(d.w, 0.5);
}

// ------------------------------------------------------------- direction

namespace
{

// A room 8 x 5 m with some boxes, as the lidar sees it from `pose` (points on
// every surface within range, +-1 cm noise like the LD19's; no shadows, the
// comparison does not need them).
std::vector<Point2> room_scan(const Pose2 & pose, bool corridor = false)
{
  static unsigned noise = 12345u;
  auto jitter = [&]() {
      noise = noise * 1103515245u + 12345u;
      return ((noise >> 8) % 2001u) / 100000.0 - 0.01;
    };
  std::vector<Point2> world;
  auto wall = [&](double x0, double y0, double x1, double y1) {
      const int n = static_cast<int>(std::hypot(x1 - x0, y1 - y0) / 0.03);
      for (int i = 0; i <= n; ++i) {
        world.push_back({x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n});
      }
    };
  if (corridor) {   // two long bare walls, nothing across
    wall(-30, -1.0, 30, -1.0);
    wall(-30, 1.0, 30, 1.0);
  } else {
    wall(-4, -2.5, 4, -2.5);
    wall(4, -2.5, 4, 2.5);
    wall(4, 2.5, -4, 2.5);
    wall(-4, 2.5, -4, -2.5);
    wall(1.5, 0.8, 2.0, 0.8);
    wall(2.0, 0.8, 2.0, 1.3);
    wall(-1.0, -1.2, -0.4, -1.6);
  }
  std::vector<Point2> scan;
  for (const Point2 & w : world) {
    const Pose2 seen = rover_depth::relative(pose, Pose2{w.x, w.y, 0.0});
    if (std::hypot(seen.x, seen.y) < 6.0) {
      scan.push_back({seen.x + jitter(), seen.y + jitter()});
    }
  }
  return scan;
}

// Drive `steps` of `step` metres; the wheels report `told` times the true move.
DirectionWatch::State drive(double told, int steps = 6, bool corridor = false, double step = 0.08)
{
  DirectionWatch watch;
  // In the corridor straight along it: the walls slide along themselves.
  Pose2 truth{-1.0, 0.3, corridor ? 0.0 : 0.1};
  Pose2 odom{5.0, -2.0, 1.0};   // odometry has its own origin
  double t = 0.0;
  for (int k = 0; k <= steps; ++k) {
    watch.feed(room_scan(truth, corridor), odom, t);
    t += 0.4;
    truth.x += step * std::cos(truth.th);
    truth.y += step * std::sin(truth.th);
    odom.x += told * step * std::cos(odom.th);
    odom.y += told * step * std::sin(odom.th);
  }
  return watch.state();
}

}  // namespace

TEST(DirectionWatch, AgreesWhenTheRobotGoesWhereTheWheelsSay)
{
  EXPECT_EQ(drive(1.0), DirectionWatch::State::kOk);
}

TEST(DirectionWatch, NoticesADriveMountedTheOtherWayRound)
{
  EXPECT_EQ(drive(-1.0), DirectionWatch::State::kReversed);
}

TEST(DirectionWatch, OneOddComparisonIsNotEnough)
{
  // 0.16 m covers one comparison (0.12 m), not two.
  EXPECT_NE(drive(-1.0, 2), DirectionWatch::State::kReversed);
}

TEST(DirectionWatch, CannotTellWithTheWheelsInTheAirOrInABareCorridor)
{
  EXPECT_EQ(drive(1.0, 6, false, 0.0) , DirectionWatch::State::kUnknown);   // standing
  // Wheels turning in the air: the scans do not move.
  DirectionWatch watch;
  Pose2 odom;
  for (int k = 0; k < 8; ++k) {
    watch.feed(room_scan(Pose2{0.5, 0.0, 0.0}), odom, 0.4 * k);
    odom.x += 0.08;
  }
  EXPECT_EQ(watch.state(), DirectionWatch::State::kUnknown);
  EXPECT_EQ(drive(-1.0, 8, true), DirectionWatch::State::kUnknown);
}

TEST(DirectionWatch, ResetForgetsIt)
{
  DirectionWatch watch;
  Pose2 truth, odom;
  for (int k = 0; k < 8; ++k) {
    watch.feed(room_scan(truth), odom, 0.4 * k);
    truth.x += 0.08;
    odom.x -= 0.08;
  }
  ASSERT_EQ(watch.state(), DirectionWatch::State::kReversed);
  watch.reset();
  EXPECT_EQ(watch.state(), DirectionWatch::State::kUnknown);
}
