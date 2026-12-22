// When the traverse is drawn again: hand-made costmaps (no ROS).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rover_traverse/clearance.hpp"

using nav2_costmap_2d::Costmap2D;
using rover_traverse::ClearanceConfig;
using rover_traverse::Point;

namespace
{

constexpr double RES = 0.05;

// A 6 x 6 m map, all free.
Costmap2D empty_map(unsigned char value = 0)
{
  return Costmap2D(120, 120, RES, 0.0, 0.0, value);
}

// Inflation as the robot's costmap has it round obstacle cells: lethal on
// the cell, inscribed within r, then 252 * exp(-3 (d - r)) out to 0.63 m.
void inflate(Costmap2D & m, const std::vector<Point> & obstacles, double r = 0.375)
{
  for (unsigned int j = 0; j < m.getSizeInCellsY(); ++j) {
    for (unsigned int i = 0; i < m.getSizeInCellsX(); ++i) {
      double x = 0;
      double y = 0;
      m.mapToWorld(i, j, x, y);
      double d = 1e9;
      for (const auto & o : obstacles) {
        d = std::min(d, std::hypot(x - o.x, y - o.y));
      }
      unsigned char c = 0;
      if (d < RES / 2) {
        c = nav2_costmap_2d::LETHAL_OBSTACLE;
      } else if (d <= r) {
        c = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
      } else if (d <= 0.63 + r) {
        c = static_cast<unsigned char>(252.0 * std::exp(-3.0 * (d - r)));
      }
      m.setCost(i, j, std::max(m.getCost(i, j), c));
    }
  }
}

// A straight leg along y = 3 from x = 0.5 to 5.5, a point every 5 cm.
std::vector<Point> leg()
{
  std::vector<Point> p;
  for (int k = 0; k <= 100; ++k) {
    p.push_back({0.5 + 0.05 * k, 3.0});
  }
  return p;
}

std::size_t blocked_on(const std::vector<Point> & obstacles_drawn,
                       const std::vector<Point> & obstacles_now, std::size_t from = 0)
{
  const ClearanceConfig cfg;
  Costmap2D drawn_map = empty_map();
  inflate(drawn_map, obstacles_drawn);
  Costmap2D now_map = empty_map();
  inflate(now_map, obstacles_now);
  const auto points = leg();
  return rover_traverse::first_blocked(rover_traverse::seen_costs(points, drawn_map, cfg),
                                       rover_traverse::seen_costs(points, now_map, cfg), from,
                                       cfg);
}

}  // namespace

TEST(Clearance, NothingChangedKeepsTheTraverse)
{
  EXPECT_EQ(blocked_on({}, {}), leg().size());
}

TEST(Clearance, ABoxPutDownBesideTheLegDrawsItAgain)
{
  // 45 cm off the line, outside the robot's circle (37.5 cm): IsPathValid
  // kept such a leg and the robot passed the box at 11 cm.
  const std::size_t i = blocked_on({}, {{3.0, 3.45}});
  ASSERT_LT(i, leg().size());
  EXPECT_LT(leg()[i].x, 3.0);   // found where the leg comes near it ...
  EXPECT_GT(leg()[i].x, 2.0);   // ... not anywhere else
}

TEST(Clearance, AnObstacleFartherThanTheLegsKeepChangesNothing)
{
  EXPECT_EQ(blocked_on({}, {{3.0, 3.7}}), leg().size());   // cost ~100 on the line
  EXPECT_EQ(blocked_on({}, {{3.0, 4.5}}), leg().size());   // outside the inflation
}

TEST(Clearance, WhereTheTraverseHadToGoCloseItMayStaySo)
{
  // Drawn 50 cm from a door post (cost ~173 > comfort): kept while the post
  // stays there, drawn again when something comes nearer.
  EXPECT_EQ(blocked_on({{3.0, 3.5}}, {{3.0, 3.5}}), leg().size());
  EXPECT_LT(blocked_on({{3.0, 3.5}}, {{3.0, 3.42}}), leg().size());
}

TEST(Clearance, WhatTheRobotHasPassedDoesNotCount)
{
  const auto points = leg();
  const std::size_t robot = rover_traverse::nearest(points, 3.0, 3.1);
  EXPECT_NEAR(points[robot].x, 3.0, 1e-9);
  EXPECT_EQ(blocked_on({}, {{1.5, 3.45}}, robot), points.size());
  EXPECT_LT(blocked_on({}, {{4.5, 3.45}}, robot), points.size());
}

TEST(Clearance, AnObstacleOnTheLegDrawsItAgain)
{
  EXPECT_LT(blocked_on({}, {{4.0, 3.0}}), leg().size());
}

TEST(Clearance, AGoalByAWallIsNotRedrawnForever)
{
  // The last points were drawn in the robot's circle of a wall (the goal is
  // there): that alone must not draw the traverse again every second.
  EXPECT_EQ(blocked_on({{5.7, 3.0}}, {{5.7, 3.0}}), leg().size());
}

TEST(Clearance, UnknownSpaceCountsAsComfortWhenItMayBeCrossed)
{
  ClearanceConfig cfg;
  const Costmap2D unknown = empty_map(nav2_costmap_2d::NO_INFORMATION);
  EXPECT_EQ(rover_traverse::seen_cost(unknown, 3.0, 3.0, cfg), cfg.comfort_cost);
  EXPECT_EQ(rover_traverse::seen_cost(unknown, -1.0, 3.0, cfg), cfg.comfort_cost);
  cfg.allow_unknown = false;
  EXPECT_EQ(rover_traverse::seen_cost(unknown, 3.0, 3.0, cfg), nav2_costmap_2d::LETHAL_OBSTACLE);

  // A map growing into explored space (mapping as it goes) is no reason to
  // draw again unless something is near the line.
  ClearanceConfig allow;
  const auto points = leg();
  Costmap2D free_map = empty_map();
  EXPECT_EQ(rover_traverse::first_blocked(rover_traverse::seen_costs(points, unknown, allow),
                                          rover_traverse::seen_costs(points, free_map, allow), 0,
                                          allow),
            points.size());
}
