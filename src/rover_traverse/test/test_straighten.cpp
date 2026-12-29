// The traverse's geometry on hand-made costmaps (no ROS).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rover_traverse/straighten.hpp"

using nav2_costmap_2d::Costmap2D;
using rover_traverse::Point;
using rover_traverse::StraightenConfig;

namespace
{

constexpr double RES = 0.05;

// A 6 x 6 m map, all free.
Costmap2D empty_map(unsigned char value = 0)
{
  return Costmap2D(120, 120, RES, 0.0, 0.0, value);
}

void set(Costmap2D & m, double x, double y, unsigned char c)
{
  unsigned int mx = 0;
  unsigned int my = 0;
  if (m.worldToMap(x, y, mx, my)) {
    m.setCost(mx, my, c);
  }
}

// Inflation as the robot's costmap has it around obstacle cells: lethal on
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

// A path through `corners`, a point per cell, with a sideways wobble.
std::vector<Point> dense_path(const std::vector<Point> & corners, double wobble = 0.0)
{
  auto pts = rover_traverse::densify(corners, RES);
  for (std::size_t k = 1; k + 1 < pts.size(); ++k) {
    pts[k].y += (k % 2 ? wobble : -wobble);
  }
  return pts;
}

unsigned char max_cost(const Costmap2D & m, const std::vector<Point> & pts)
{
  StraightenConfig cfg;
  unsigned char worst = 0;
  for (const auto & p : rover_traverse::densify(pts, RES / 2)) {
    worst = std::max(worst, rover_traverse::cost_at(m, p.x, p.y, cfg));
  }
  return worst;
}

std::vector<Point> corners_of(const std::vector<Point> & path, const Costmap2D & m,
                              const StraightenConfig & cfg = StraightenConfig())
{
  std::vector<Point> out;
  for (auto i : rover_traverse::straighten(path, m, cfg)) {
    out.push_back(path[i]);
  }
  return out;
}

}  // namespace

TEST(Straighten, OpenFloorIsOneStraightLeg)
{
  auto m = empty_map();
  // A planner's wandering path: three bends and a wobble.
  auto path = dense_path({{0.5, 0.5}, {2.0, 1.2}, {3.0, 0.8}, {5.5, 1.5}}, 0.02);
  auto c = corners_of(path, m);
  ASSERT_EQ(c.size(), 2u);
  EXPECT_DOUBLE_EQ(c.front().x, path.front().x);
  EXPECT_DOUBLE_EQ(c.back().y, path.back().y);
}

TEST(Straighten, GoesRoundAWallNotThroughIt)
{
  auto m = empty_map();
  std::vector<Point> wall;
  for (double y = 0.0; y <= 3.5; y += RES) {
    wall.push_back({3.0, y});
  }
  inflate(m, wall);
  // Up, over the end of the wall well clear, and down the other side.
  auto path = dense_path({{1.0, 1.0}, {1.0, 5.0}, {5.0, 5.0}, {5.0, 1.0}});
  const auto before = max_cost(m, path);
  auto c = corners_of(path, m);
  EXPECT_GE(c.size(), 3u);      // it has to turn round the wall's end
  EXPECT_LE(c.size(), 4u);      // but not more than the planned path did
  const auto after = max_cost(m, c);
  EXPECT_LT(after, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_LE(after, std::max<unsigned char>(before, StraightenConfig().comfort_cost));
}

TEST(Straighten, KeepsTheComfortDistanceOffThings)
{
  auto m = empty_map();
  // A pillar on the straight line; the planned path went round it.
  inflate(m, {{3.0, 1.0}});
  auto path = dense_path({{0.5, 1.0}, {1.8, 2.3}, {4.2, 2.3}, {5.5, 1.0}});
  ASSERT_LE(max_cost(m, path), StraightenConfig().comfort_cost);
  auto c = corners_of(path, m);
  EXPECT_GE(c.size(), 3u);      // not through the pillar's inflation
  EXPECT_LE(max_cost(m, c), StraightenConfig().comfort_cost);
  // A pillar so low on cost (peak 100) that the comfort distance is kept
  // anyway: straight past it.
  auto low = empty_map();
  for (unsigned int j = 0; j < low.getSizeInCellsY(); ++j) {
    for (unsigned int i = 0; i < low.getSizeInCellsX(); ++i) {
      double x = 0;
      double y = 0;
      low.mapToWorld(i, j, x, y);
      const double d = std::hypot(x - 3.0, y - 1.0);
      if (d < 0.5) {
        low.setCost(i, j, static_cast<unsigned char>(100.0 * (1.0 - d / 0.5)));
      }
    }
  }
  EXPECT_EQ(corners_of(path, low).size(), 2u);
}

TEST(Straighten, ADoorwayKeepsItsCornerButTheRoomIsCrossedStraight)
{
  auto m = empty_map();
  // A wall across the map at y = 3 with a 1.2 m doorway at x 2.4..3.6.
  std::vector<Point> wall;
  for (double x = 0.0; x <= 6.0; x += RES) {
    if (x < 2.4 || x > 3.6) {
      wall.push_back({x, 3.0});
    }
  }
  inflate(m, wall);
  auto path = dense_path({{1.0, 0.5}, {1.5, 1.5}, {3.0, 2.4}, {3.0, 3.6}, {4.5, 4.5},
                          {5.0, 5.5}});
  const auto before = max_cost(m, path);
  auto c = corners_of(path, m);
  EXPECT_LT(c.size(), 6u);
  EXPECT_LT(max_cost(m, c), nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  // As close as the planned path went or the comfort distance, no closer.
  EXPECT_LE(max_cost(m, c), std::max<unsigned char>(before, StraightenConfig().comfort_cost));
  // The doorway is passed through its middle third, as planned.
  bool through_door = false;
  for (const auto & p : rover_traverse::densify(c, RES)) {
    through_door |= std::abs(p.y - 3.0) < RES && p.x > 2.6 && p.x < 3.4;
  }
  EXPECT_TRUE(through_door);
}

TEST(Straighten, AStartOffTheWayComesBackToItAsSoonAsThePlanDoes)
{
  // Costs growing away from the line y = 1, as beside a taught way: 128 at
  // 0.15 m, 200 a metre farther. The robot starts 0.7 m off it.
  auto m = empty_map();
  for (unsigned int j = 0; j < m.getSizeInCellsY(); ++j) {
    for (unsigned int i = 0; i < m.getSizeInCellsX(); ++i) {
      double x = 0;
      double y = 0;
      m.mapToWorld(i, j, x, y);
      const double d = std::abs(y - 1.0);
      m.setCost(i, j, static_cast<unsigned char>(
          d <= 0.15 ? 128.0 * d / 0.15 : 128.0 + 72.0 * std::min(d - 0.15, 1.0)));
    }
  }
  const auto path = dense_path({{0.5, 1.7}, {1.2, 1.0}, {5.5, 1.0}});
  const auto c = corners_of(path, m);
  EXPECT_LE(c.size(), 4u);
  StraightenConfig cfg;
  double planned = 0.0;
  double driven = 0.0;
  for (std::size_t k = 1; k < path.size(); ++k) {
    planned += rover_traverse::length_above(m, path[k - 1], path[k], cfg);
  }
  for (std::size_t k = 1; k < c.size(); ++k) {
    driven += rover_traverse::length_above(m, c[k - 1], c[k], cfg);
  }
  EXPECT_LE(driven, planned + 2 * cfg.above_slack);
  EXPECT_LT(driven, 1.6);       // straight to the goal it was 3.9 m
}

TEST(Straighten, UnknownSpaceIsCrossedOnlyWhenAllowed)
{
  auto m = empty_map();
  for (double x = 2.0; x <= 4.0; x += RES) {
    for (double y = 0.0; y <= 6.0; y += RES) {
      set(m, x, y, nav2_costmap_2d::NO_INFORMATION);
    }
  }
  auto path = dense_path({{0.5, 1.0}, {3.0, 2.0}, {5.5, 1.0}});
  EXPECT_EQ(corners_of(path, m).size(), 2u);
  StraightenConfig closed;
  closed.allow_unknown = false;
  // Not straightened through it: the planned points are kept.
  EXPECT_GT(corners_of(path, m, closed).size(), 2u);
}

TEST(Straighten, ShortPathsComeBackAsTheyAre)
{
  auto m = empty_map();
  EXPECT_TRUE(rover_traverse::straighten({}, m, StraightenConfig()).empty());
  EXPECT_EQ(rover_traverse::straighten({{1, 1}}, m, StraightenConfig()).size(), 1u);
  EXPECT_EQ(rover_traverse::straighten({{1, 1}, {2, 2}}, m, StraightenConfig()).size(), 2u);
}

TEST(Densify, StepsAreAtMostTheStepAndCornersStay)
{
  std::vector<Point> corners{{0, 0}, {1, 0}, {1, 0.33}};
  auto d = rover_traverse::densify(corners, 0.05);
  EXPECT_DOUBLE_EQ(d.front().x, 0.0);
  EXPECT_DOUBLE_EQ(d.back().y, 0.33);
  bool has_corner = false;
  for (std::size_t k = 1; k < d.size(); ++k) {
    EXPECT_LE(std::hypot(d[k].x - d[k - 1].x, d[k].y - d[k - 1].y), 0.05 + 1e-9);
    has_corner |= (d[k].x == 1.0 && d[k].y == 0.0);
  }
  EXPECT_TRUE(has_corner);
}
