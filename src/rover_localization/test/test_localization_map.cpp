#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "rover_localization/localization_map.hpp"
#include "world.hpp"

using rover_localization::KeeperConfig;
using rover_localization::LocalizationMap;
using rover_localization::Pose2;
using rover_localization::kOccupied;
using rover_localization::test::World;

namespace
{

World saved_map()
{
  World w(10.0, 8.0);
  w.walls();
  w.box(4.0, 3.0, 4.6, 3.6);     // a table, taken away since
  return w;
}

World hall_now()
{
  World w(10.0, 8.0);
  w.walls();
  w.box(2.0, 0.5, 2.5, 0.9);     // a box brought in
  return w;
}

int8_t at(const LocalizationMap & m, double x, double y)
{
  int cx = 0, cy = 0;
  EXPECT_TRUE(m.info().to_cell(x, y, cx, cy));
  return m.map()[m.info().index(cx, cy)];
}

// The robot drives a loop round the room, scanning at 10 Hz, for `seconds`.
void drive(LocalizationMap & m, const World & hall, double seconds, double t0 = 0.0)
{
  for (double t = 0.0; t < seconds; t += 0.1) {
    const double a = t * 0.2;
    const Pose2 robot{4.0 + 2.5 * std::cos(a), 2.0 + 2.0 * std::sin(a), a + M_PI / 2};
    m.integrate(robot, hall.scan(robot), -M_PI, 2 * M_PI / 450, 0.05, 12.0, t0 + t);
  }
}

int walls_lost(const LocalizationMap & m, const World & saved, const World & hall)
{
  int n = 0;
  for (std::size_t i = 0; i < saved.cells.size(); ++i) {
    n += saved.cells[i] >= kOccupied && hall.cells[i] >= kOccupied &&
      m.map()[i] < kOccupied;
  }
  return n;
}

}  // namespace

TEST(LocalizationMap, LearnsWhatWasBroughtInAndTakenAway)
{
  const World saved = saved_map();
  const World hall = hall_now();
  LocalizationMap m(saved.info, saved.cells);
  drive(m, hall, 60.0);
  EXPECT_GE(at(m, 2.25, 0.5), kOccupied) << "the new box";
  EXPECT_LT(at(m, 4.0, 3.3), kOccupied) << "the table's side seen through";
  EXPECT_LT(at(m, 4.3, 3.0), kOccupied);
  EXPECT_EQ(walls_lost(m, saved, hall), 0) << "a wall still there was taken off";
  EXPECT_GT(m.added(), 5u);
  EXPECT_GT(m.removed(), 10u);
}

TEST(LocalizationMap, WallsGrazedByBeamsStay)
{
  // Driving along a wall close by: beams graze it at a few degrees.
  const World saved = saved_map();
  LocalizationMap m(saved.info, saved.cells);
  for (double t = 0.0; t < 60.0; t += 0.1) {
    const double x = 1.0 + std::fmod(t * 0.4, 7.0);
    const Pose2 robot{x, -1.5, 0.0};
    m.integrate(robot, saved.scan(robot), -M_PI, 2 * M_PI / 450, 0.05, 12.0, t);
  }
  EXPECT_EQ(walls_lost(m, saved, saved), 0);
}

TEST(LocalizationMap, SomeoneWalkingByIsNeverLearned)
{
  const World saved = saved_map();
  LocalizationMap m(saved.info, saved.cells);
  const Pose2 robot{6.5, 4.0, 0.0};
  for (double t = 0.0; t < 120.0; t += 0.1) {
    World hall = saved_map();
    const double px = 1.0 + std::fmod(t * 0.8, 7.5);   // walks across, again and again
    hall.box(px, 5.0, px + 0.3, 5.3);
    m.integrate(robot, hall.scan(robot), -M_PI, 2 * M_PI / 450, 0.05, 12.0, t);
  }
  EXPECT_EQ(m.added(), 0u);
}

TEST(LocalizationMap, StandingInFrontOfABoxIsNotLookingAtItLong)
{
  // 5 s at 10 Hz is 50 scans but 10 looks: not yet enough (add_after 20).
  const World saved = saved_map();
  const World hall = hall_now();
  LocalizationMap m(saved.info, saved.cells);
  const Pose2 robot{2.2, 2.0, -M_PI / 2};   // looking at the box's top face (cells 0.90-0.95)
  for (double t = 0.0; t < 5.0; t += 0.1) {
    m.integrate(robot, hall.scan(robot), -M_PI, 2 * M_PI / 450, 0.05, 12.0, t);
  }
  EXPECT_LT(at(m, 2.25, 0.92), kOccupied);
  for (double t = 5.0; t < 15.0; t += 0.1) {
    m.integrate(robot, hall.scan(robot), -M_PI, 2 * M_PI / 450, 0.05, 12.0, t);
  }
  EXPECT_GE(at(m, 2.25, 0.92), kOccupied);
}

TEST(LocalizationMap, KeptAndRestored)
{
  const World saved = saved_map();
  const World hall = hall_now();
  LocalizationMap m(saved.info, saved.cells);
  drive(m, hall, 60.0);
  LocalizationMap again(saved.info, saved.cells);
  ASSERT_TRUE(again.restore(m.map()));
  EXPECT_EQ(again.map(), m.map());
  EXPECT_FALSE(again.restore(std::vector<int8_t>(10, 0)));
  // ...and what it learned from the kept map holds when the box is taken away again.
  drive(again, saved_map(), 60.0, 100.0);
  EXPECT_LT(at(again, 2.25, 0.5), kOccupied);
}
