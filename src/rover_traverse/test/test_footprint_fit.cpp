// Whether the robot's outline fits along a traverse: hand-made costmaps (no ROS).
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rover_traverse/footprint_fit.hpp"

using nav2_costmap_2d::Costmap2D;
using rover_traverse::first_misfit;
using rover_traverse::outline_hits;
using rover_traverse::Point;

namespace
{

constexpr double RES = 0.05;

Costmap2D empty_map()
{
  return Costmap2D(160, 120, RES, 0.0, 0.0, 0);   // 8 x 6 m
}

void box(Costmap2D & m, double x0, double y0, double x1, double y1)
{
  for (double y = y0; y <= y1 + 1e-9; y += RES / 2) {
    for (double x = x0; x <= x1 + 1e-9; x += RES / 2) {
      unsigned int i = 0, j = 0;
      if (m.worldToMap(x, y, i, j)) {
        m.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
}

// The real robot's outline from its axle (base_footprint): 0.44 m ahead,
// 0.10 m behind, 0.315 m to each side.
std::vector<Point> robot()
{
  return {{0.44, 0.315}, {0.44, -0.315}, {-0.103, -0.315}, {-0.103, 0.315}};
}

std::vector<Point> line(const std::vector<Point> & corners, double step = 0.05)
{
  std::vector<Point> out;
  for (std::size_t i = 1; i < corners.size(); ++i) {
    const Point a = corners[i - 1], b = corners[i];
    const int n = static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / step));
    for (int k = 0; k < n; ++k) {
      out.push_back({a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n});
    }
  }
  out.push_back(corners.back());
  return out;
}

}  // namespace

TEST(FootprintFit, StraightThroughAGapItIsWideEnoughFor)
{
  // 0.75 m of free cells between the boxes: 6 cm each side of the 0.63 m robot.
  Costmap2D m = empty_map();
  box(m, 3.0, 0.0, 3.5, 2.6);
  box(m, 3.0, 3.4, 3.5, 6.0);
  const auto traverse = line({{0.5, 3.0}, {7.5, 3.0}});
  EXPECT_FALSE(first_misfit(traverse, robot(), m).found);
}

TEST(FootprintFit, AGapTheCircleGoesThroughButTheRobotDoesNot)
{
  // 0.60 m of free cells: narrower than the robot.
  Costmap2D m = empty_map();
  box(m, 3.0, 0.0, 3.5, 2.62);
  box(m, 3.0, 3.28, 3.5, 6.0);
  const auto traverse = line({{0.5, 2.98}, {7.5, 2.98}});
  const auto f = first_misfit(traverse, robot(), m);
  ASSERT_TRUE(f.found);
  EXPECT_FALSE(f.turning);
  EXPECT_NEAR(f.x, 3.0 - 0.44, 0.1);   // its nose reaches the boxes first
}

TEST(FootprintFit, TurningOnTheSpotByABoxDoesNotFit)
{
  // The traverse bends 90 deg at (4, 3), a box 0.5 m straight ahead of the
  // bend: the planner's circle (0.315) keeps clear of it all the way, the
  // nose (0.44) stops short of it, but a front corner (0.54) turning round
  // sweeps through it.
  Costmap2D m = empty_map();
  box(m, 4.5, 2.9, 4.6, 3.1);
  const auto traverse = line({{1.0, 3.0}, {4.0, 3.0}, {4.0, 0.5}});
  for (const auto & p : traverse) {
    ASSERT_GT(std::hypot(p.x - 4.5, p.y - 3.0), 0.315);
  }
  const auto f = first_misfit(traverse, robot(), m);
  ASSERT_TRUE(f.found);
  EXPECT_TRUE(f.turning);
  EXPECT_NEAR(f.x, 4.0, 0.05);
  EXPECT_NEAR(f.y, 3.0, 0.05);
  // Without the turn (stopping at the bend) it fits.
  EXPECT_FALSE(first_misfit(line({{1.0, 3.0}, {4.4, 3.0}}), robot(), m).found);
}

TEST(FootprintFit, WhereTheRobotStandsAndTheGoalAreLeftOut)
{
  // Something right behind the robot's start and beside the goal (a table).
  Costmap2D m = empty_map();
  box(m, 0.75, 3.0, 0.85, 3.3);
  box(m, 7.1, 3.25, 7.3, 3.6);
  const auto traverse = line({{1.0, 3.0}, {7.0, 3.0}});
  EXPECT_FALSE(first_misfit(traverse, robot(), m).found);
}

TEST(FootprintFit, AGridPathsKinksAreNotTurnsOnTheSpot)
{
  // A staircase of 5 cm steps (a grid path) beside a box: no turning on the
  // spot at every step, it is a diagonal line.
  Costmap2D m = empty_map();
  box(m, 3.0, 3.75, 3.2, 4.0);   // 0.35 m off the diagonal, within a corner's 0.54
  std::vector<Point> stairs;
  for (int k = 0; k <= 60; ++k) {
    stairs.push_back({1.0 + 0.05 * k, 1.0 + 0.05 * k});
    stairs.push_back({1.05 + 0.05 * k, 1.0 + 0.05 * k});
  }
  EXPECT_FALSE(first_misfit(stairs, robot(), m).found);
}

TEST(FootprintFit, HorizonLimitsHowFarAheadItLooks)
{
  Costmap2D m = empty_map();
  box(m, 5.0, 2.8, 5.2, 3.2);   // on the traverse 4.5 m ahead
  const auto traverse = line({{0.5, 3.0}, {7.5, 3.0}});
  rover_traverse::FitConfig cfg;
  EXPECT_TRUE(first_misfit(traverse, robot(), m, cfg).found);
  cfg.horizon = 3.0;
  EXPECT_FALSE(first_misfit(traverse, robot(), m, cfg).found);
}

TEST(FootprintFit, OutlineEdgesOnly)
{
  // An obstacle cell under an edge hits; one well inside the outline (the
  // robot standing over it, only possible at the start) is not seen, as by
  // the controller.
  Costmap2D m = empty_map();
  box(m, 2.0, 2.0, 2.0, 2.0);
  EXPECT_TRUE(outline_hits(robot(), 2.0 - 0.44, 2.0, 0.0, m));
  EXPECT_FALSE(outline_hits(robot(), 2.0 - 0.2, 2.0, 0.0, m));
}
