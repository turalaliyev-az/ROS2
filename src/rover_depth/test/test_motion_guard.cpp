#include <gtest/gtest.h>

#include <cmath>
#include <random>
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
  // 0.12 m covers one comparison (0.08 m), not two; 0.20 m both.
  EXPECT_NE(drive(-1.0, 6, false, 0.02), DirectionWatch::State::kReversed);
  EXPECT_EQ(drive(-1.0, 10, false, 0.02), DirectionWatch::State::kReversed);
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

// Turn on the spot (or in a curve, with `step`) with the wheels' axle where
// told (end = 0) or `shift` ahead of it (end = 1), the motors as told (motor =
// 1) or turned round (-1). The scans are in the told frame, as on the robot,
// `late` rad behind the odometry while turning.
rover_depth::DirectionWatch turn(
  int end, double motor = 1.0, double shift = 0.34, double angle = 1.2, double step = 0.0,
  double late = 0.0, double watch_shift = 0.34)
{
  rover_depth::DirectionConfig cfg;
  cfg.axle_shift = watch_shift;
  DirectionWatch watch(cfg);
  Pose2 axle{-0.5, 0.2, 0.3};   // the real rotation centre
  Pose2 odom{2.0, 1.0, -0.7};
  const double dth = 0.05;
  const int steps = static_cast<int>(std::lround(angle / dth));
  double t = 0.0;
  for (int k = 0; k <= steps; ++k) {
    Pose2 seen = axle;
    seen.th -= k > 0 ? late : 0.0;
    const auto told = rover_depth::apply(seen, end ? -shift : 0.0, 0.0);
    watch.feed(room_scan(Pose2{told.x, told.y, seen.th}), odom, t);
    t += 0.1;
    axle.x += motor * step * std::cos(axle.th + dth / 2);
    axle.y += motor * step * std::sin(axle.th + dth / 2);
    axle.th += dth;
    odom.x += step * std::cos(odom.th + dth / 2);
    odom.y += step * std::sin(odom.th + dth / 2);
    odom.th += dth;
  }
  return watch;
}

TEST(DirectionWatch, ATurnOnTheSpotTellsWhichEndTheAxleIsAt)
{
  EXPECT_EQ(turn(0).axle(), DirectionWatch::State::kOk);
  const DirectionWatch other = turn(1);
  EXPECT_EQ(other.axle(), DirectionWatch::State::kReversed);
  EXPECT_TRUE(other.wrong());
  // It has not driven anywhere: which way the motors go is not known yet.
  EXPECT_EQ(other.state(), DirectionWatch::State::kUnknown);
  // Robots whose axle is at the front, seen from the camera.
  EXPECT_EQ(turn(1, 1.0, -0.34, 1.2, 0.0, 0.0, -0.34).axle(), DirectionWatch::State::kReversed);
  EXPECT_EQ(turn(0, 1.0, -0.34, 1.2, 0.0, 0.0, -0.34).axle(), DirectionWatch::State::kOk);
}

TEST(DirectionWatch, ATurnTellsWithTheScansALittleBehindTheOdometry)
{
  EXPECT_EQ(turn(0, 1.0, 0.34, 1.2, 0.0, 0.05).axle(), DirectionWatch::State::kOk);
  EXPECT_EQ(turn(1, 1.0, 0.34, 1.2, 0.0, 0.05).axle(), DirectionWatch::State::kReversed);
}

TEST(DirectionWatch, OneTurnedComparisonIsNotEnough)
{
  EXPECT_FALSE(turn(1, 1.0, 0.34, 0.5).wrong());   // room for one comparison (0.36 rad)
}

TEST(DirectionWatch, WithTheAxleInTheMiddleATurnSaysNothing)
{
  const DirectionWatch w = turn(0, 1.0, 0.0, 1.2, 0.0, 0.0, 0.0);
  EXPECT_EQ(w.axle(), DirectionWatch::State::kUnknown);
  EXPECT_FALSE(w.wrong());
}

TEST(DirectionWatch, ACurveTellsBothApart)
{
  // 3 cm per 0.05 rad: a curve of 0.6 m radius.
  const DirectionWatch right = turn(0, 1.0, 0.34, 1.5, 0.03);
  EXPECT_EQ(right.state(), DirectionWatch::State::kOk);
  EXPECT_EQ(right.axle(), DirectionWatch::State::kOk);
  const DirectionWatch platform = turn(1, -1.0, 0.34, 1.5, 0.03);
  EXPECT_EQ(platform.state(), DirectionWatch::State::kReversed);
  EXPECT_EQ(platform.axle(), DirectionWatch::State::kReversed);
  const DirectionWatch motors = turn(0, -1.0, 0.34, 1.5, 0.03);
  EXPECT_EQ(motors.state(), DirectionWatch::State::kReversed);
  EXPECT_EQ(motors.axle(), DirectionWatch::State::kOk);
  const DirectionWatch axle = turn(1, 1.0, 0.34, 1.5, 0.03);
  EXPECT_EQ(axle.state(), DirectionWatch::State::kOk);
  EXPECT_EQ(axle.axle(), DirectionWatch::State::kReversed);
}

TEST(DirectionWatch, ATurnWithTheWheelsInTheAirTellsNothing)
{
  rover_depth::DirectionConfig cfg;
  cfg.axle_shift = 0.34;
  DirectionWatch watch(cfg);
  Pose2 odom;
  for (int k = 0; k < 40; ++k) {
    watch.feed(room_scan(Pose2{0.5, 0.0, 0.0}), odom, 0.1 * k);
    odom.th += 0.05;
  }
  EXPECT_FALSE(watch.wrong());
  EXPECT_EQ(watch.axle(), DirectionWatch::State::kUnknown);
}

namespace
{

struct Segment {double x0, y0, x1, y1;};

// A hall of 8 x 6 to 24 x 16 m with up to eight boxes standing in it.
std::vector<Segment> hall(unsigned seed)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> part(0.0, 1.0);
  const double a = 4.0 + 8.0 * part(rng), b = 3.0 + 5.0 * part(rng);
  std::vector<Segment> walls{{-a, -b, a, -b}, {a, -b, a, b}, {a, b, -a, b}, {-a, b, -a, -b}};
  for (int i = 0; i < 8; ++i) {
    const double x = (2.0 * part(rng) - 1.0) * a, y = (2.0 * part(rng) - 1.0) * b;
    const double w = 0.3 + 0.7 * part(rng), h = 0.3 + 0.7 * part(rng);
    if (std::hypot(x, y) < 1.5) {
      continue;
    }
    walls.push_back({x, y, x + w, y});
    walls.push_back({x + w, y, x + w, y + h});
    walls.push_back({x + w, y + h, x, y + h});
    walls.push_back({x, y + h, x, y});
  }
  return walls;
}

// What an LD19 sees of it from `lidar`: 450 rays, 12 m, 1 cm noise, shadows
// and all; in the robot's frame, which has the lidar at `told`.
std::vector<Point2> ld19(
  const std::vector<Segment> & walls, const Pose2 & lidar, const Pose2 & told, std::mt19937 & rng)
{
  std::normal_distribution<double> noise(0.0, 0.01);
  std::vector<Point2> scan;
  for (int i = 0; i < 450; ++i) {
    const double a = 2.0 * M_PI * i / 450;
    const double dx = std::cos(lidar.th + a), dy = std::sin(lidar.th + a);
    double best = 12.0;
    for (const Segment & w : walls) {
      const double ex = w.x1 - w.x0, ey = w.y1 - w.y0, det = dx * ey - dy * ex;
      if (std::abs(det) < 1e-9) {
        continue;
      }
      const double ox = w.x0 - lidar.x, oy = w.y0 - lidar.y;
      const double along = (ox * ey - oy * ex) / det, at = (ox * dy - oy * dx) / det;
      if (along > 0.0 && at >= 0.0 && at <= 1.0) {
        best = std::min(best, along);
      }
    }
    if (best < 12.0) {
      best += noise(rng);
      scan.push_back(rover_depth::apply(told, best * std::cos(a), best * std::sin(a)));
    }
  }
  return scan;
}

}  // namespace

TEST(DirectionWatch, TellsSoonAndNeverWronglyInFortyHalls)
{
  // The robot of 2026-12: the lidar 17 cm ahead of the axle; with the
  // platform turned round, 17 cm behind it. Odometry 3 % long, turns 3 %
  // short, the scans a little late.
  const Pose2 told{0.17, 0.0, 0.0};
  std::mt19937 rng(7);
  for (unsigned k = 0; k < 40; ++k) {
    const auto walls = hall(k);
    for (const bool turned : {false, true}) {
      for (const bool spin : {false, true}) {
        rover_depth::DirectionConfig cfg;
        cfg.axle_shift = 0.34;
        DirectionWatch watch(cfg);
        const double v = spin ? 0.0 : 0.3, w = spin ? 0.5 : 0.0, dt = 0.1;
        Pose2 axle{0.0, 0.0, 0.7 * k}, odom;
        double told_after = -1.0;
        for (int i = 0; i < 100 && told_after < 0.0; ++i) {
          Pose2 seen = axle;
          seen.th -= i > 3 ? 0.06 * w : 0.0;
          const Point2 at = rover_depth::apply(seen, turned ? -0.17 : 0.17, 0.0);
          watch.feed(ld19(walls, {at.x, at.y, seen.th}, told, rng), odom, i * dt);
          if ((spin ? watch.axle() : watch.state()) != DirectionWatch::State::kUnknown) {
            told_after = i * dt * (spin ? w : v);
          }
          const double way = turned ? -1.0 : 1.0;
          axle.x += way * v * dt * std::cos(axle.th);
          axle.y += way * v * dt * std::sin(axle.th);
          axle.th += w * dt;
          odom.x += 1.03 * v * dt;
          odom.th += 0.97 * w * dt;
        }
        EXPECT_EQ(watch.wrong(), turned) << "hall " << k << (spin ? ", turning" : ", straight");
        EXPECT_GT(told_after, 0.0);
        EXPECT_LT(told_after, spin ? 1.3 : 0.25) << "hall " << k;   // 75 degrees; 25 cm
      }
    }
  }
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
  EXPECT_FALSE(watch.wrong());
}
