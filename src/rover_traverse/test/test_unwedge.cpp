#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "rover_traverse/unwedge.hpp"

using rover_traverse::choose_move;
using rover_traverse::outline_clearance;
using rover_traverse::Point;
using rover_traverse::Pose2D;
using rover_traverse::turn_room;

namespace
{

// The real robot's outline from its axle: 0.44 m ahead, 0.103 m behind, 0.315 to each side.
const std::vector<Point> kRobot{{0.44, 0.315}, {0.44, -0.315}, {-0.103, -0.315}, {-0.103, 0.315}};

// Lethal cells (centres, 5 cm) filling a box.
void box(std::vector<Point> & cells, double x0, double y0, double x1, double y1)
{
  for (double x = x0; x <= x1 + 1e-9; x += 0.05) {
    for (double y = y0; y <= y1 + 1e-9; y += 0.05) {
      cells.push_back({x, y});
    }
  }
}

}  // namespace

TEST(Unwedge, ClearanceIsSignedAndCountsHalfACell)
{
  const Pose2D at{0.0, 0.0, 0.0};
  EXPECT_NEAR(outline_clearance(kRobot, at, {{0.54, 0.0}}, 0.05), 0.075, 1e-9);
  EXPECT_NEAR(outline_clearance(kRobot, at, {{0.40, 0.0}}, 0.05), -0.065, 1e-9);   // inside
  // Turned a quarter to the left, the front edge faces +y.
  EXPECT_NEAR(outline_clearance(kRobot, {0.0, 0.0, M_PI / 2}, {{0.0, 0.54}}, 0.05), 0.075, 1e-9);
  EXPECT_NEAR(turn_room(kRobot, 0.0, 0.0, {{1.0, 0.0}}, 0.05),
              1.0 - 0.025 - std::hypot(0.44, 0.315), 1e-9);
}

TEST(Unwedge, ABoxCornerInItsBackItDrivesAheadToWhereItCanTurn)
{
  // As in the changed hall: a box's corner under the outline, behind on the right.
  std::vector<Point> cells;
  box(cells, -0.30, -0.60, -0.05, -0.25);
  const Pose2D at{0.0, 0.0, 0.0};
  ASSERT_LT(outline_clearance(kRobot, at, cells, 0.05), 0.0);
  const auto m = choose_move(kRobot, at, cells);
  ASSERT_TRUE(m.has_value());
  EXPECT_TRUE(m->straight);
  // Turning round needs the corner (-0.05, -0.25) 0.541 + 0.025 + 0.03 m off: 0.49 m ahead.
  EXPECT_NEAR(m->amount, 0.50, 1e-9);
  EXPECT_GE(m->room, 0.03);
}

TEST(Unwedge, ABoxAgainstItsNoseItBacksAwayNeverIntoIt)
{
  std::vector<Point> cells;
  box(cells, 0.40, 0.0, 0.70, 0.40);
  const auto m = choose_move(kRobot, {0.0, 0.0, 0.0}, cells);
  ASSERT_TRUE(m.has_value());
  EXPECT_TRUE(m->straight);
  EXPECT_NEAR(m->amount, -0.20, 1e-9);
}

TEST(Unwedge, FreeToTurnNothingToDo)
{
  std::vector<Point> cells;
  box(cells, 1.5, -1.0, 1.7, 1.0);
  EXPECT_FALSE(choose_move(kRobot, {0.0, 0.0, 0.0}, cells).has_value());
  EXPECT_FALSE(choose_move(kRobot, {0.0, 0.0, 0.0}, {}).has_value());
}

TEST(Unwedge, BoxedInOnEverySideItStays)
{
  // Walls 1 cm off every edge: every move or turn brings it nearer.
  std::vector<Point> cells;
  box(cells, 0.475, -0.40, 0.475, 0.40);
  box(cells, -0.138, -0.40, -0.138, 0.40);
  box(cells, -0.10, 0.35, 0.45, 0.35);
  box(cells, -0.10, -0.35, 0.45, -0.35);
  EXPECT_FALSE(choose_move(kRobot, {0.0, 0.0, 0.0}, cells).has_value());
}

TEST(Unwedge, TooNarrowToTurnRoundItTurnsStraightInTheCorridor)
{
  // A corridor 0.85 m between cell centres: nowhere to turn round. Turned
  // 10 deg, its front-left corner is 1 cm off the left wall.
  std::vector<Point> cells;
  box(cells, -2.0, 0.425, 2.0, 0.425);
  box(cells, -2.0, -0.425, 2.0, -0.425);
  const Pose2D at{0.0, 0.0, 10.0 * M_PI / 180.0};
  ASSERT_LT(outline_clearance(kRobot, at, cells, 0.05), 0.02);
  const auto m = choose_move(kRobot, at, cells);
  ASSERT_TRUE(m.has_value());
  EXPECT_FALSE(m->straight);
  EXPECT_NEAR(m->amount, -0.175, 1e-9);     // straight along the corridor again
  EXPECT_GT(m->room, 0.07);
}
