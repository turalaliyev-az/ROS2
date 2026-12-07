#include <gtest/gtest.h>

#include <cmath>

#include "warehouse_sim/stacker.hpp"

using warehouse_sim::Axis;
using warehouse_sim::IoStation;
using warehouse_sim::Rack;
using warehouse_sim::RackGeometry;
using warehouse_sim::Stacker;
using warehouse_sim::StackerConfig;
using Error = Stacker::Error;
using Loc = Stacker::Location;

namespace
{
constexpr double kDt = 0.01;

Loc cell(int c, int l) {return Loc{false, c, l};}
Loc io() {return Loc{true, 0, 0};}

struct World
{
  Rack rack{RackGeometry{}};
  IoStation station;
  StackerConfig cfg;
  Stacker stacker{rack, station, cfg};

  // Step until the order ends; returns its time.
  double run(double limit_s = 120.0)
  {
    double t = 0.0;
    while (!stacker.finished() && t < limit_s) {
      stacker.step(kDt);
      t += kDt;
      // The forks never travel or lift while reaching out, beyond tolerance.
      if (std::abs(stacker.fork()) > 1e-3) {
        EXPECT_LE(std::abs(stacker.vx()), 1e-9);
      }
    }
    return t;
  }
};
}  // namespace

TEST(Stacker, CellToCellMovesTheBox)
{
  World w;
  w.rack.at(2, 3) = {true, "KLT-0042"};
  ASSERT_EQ(w.stacker.start(cell(2, 3), cell(8, 9), "KLT-0042"), Error::None);
  const double t = w.run();
  EXPECT_TRUE(w.stacker.finished());
  EXPECT_EQ(w.stacker.error(), Error::None);
  EXPECT_FALSE(w.rack.at(2, 3).occupied);
  EXPECT_TRUE(w.rack.at(8, 9).occupied);
  EXPECT_EQ(w.rack.at(8, 9).item, "KLT-0042");
  EXPECT_FALSE(w.stacker.carrying());
  EXPECT_EQ(w.stacker.last_item(), "KLT-0042");
  EXPECT_NEAR(w.stacker.fork(), 0.0, 1e-9);
  // A plausible cycle: two travels plus four fork strokes and the lifts.
  const double stroke = Axis::move_time(w.cfg.rack_reach, w.cfg.fork_speed, w.cfg.fork_accel);
  EXPECT_GT(t, 4 * stroke);
  EXPECT_LT(t, 30.0);
  EXPECT_NEAR(t, w.stacker.elapsed(), 0.02);
}

TEST(Stacker, StoreFromTheRoversDeck)
{
  World w;
  w.station = {true, true, "KLT-0101"};
  ASSERT_EQ(w.stacker.start(io(), cell(0, 0), ""), Error::None);
  w.run();
  EXPECT_EQ(w.stacker.error(), Error::None);
  EXPECT_FALSE(w.station.box_present);
  EXPECT_EQ(w.rack.at(0, 0).item, "KLT-0101");
}

TEST(Stacker, RetrieveOntoTheRoversDeck)
{
  World w;
  w.rack.at(9, 9) = {true, "KLT-0099"};
  w.station = {true, false, ""};
  ASSERT_EQ(w.stacker.start(cell(9, 9), io(), "KLT-0099"), Error::None);
  w.run();
  EXPECT_EQ(w.stacker.error(), Error::None);
  EXPECT_TRUE(w.station.box_present);
  EXPECT_EQ(w.station.item, "KLT-0099");
  EXPECT_FALSE(w.rack.at(9, 9).occupied);
}

TEST(Stacker, RefusesWhatCannotBeDone)
{
  World w;
  w.rack.at(1, 1) = {true, "A"};
  w.rack.at(2, 2) = {true, "B"};
  EXPECT_EQ(w.stacker.start(cell(5, 5), cell(6, 6), ""), Error::SourceEmpty);
  EXPECT_EQ(w.stacker.start(cell(1, 1), cell(2, 2), ""), Error::TargetOccupied);
  EXPECT_EQ(w.stacker.start(cell(1, 1), cell(3, 3), "B"), Error::WrongItem);
  EXPECT_EQ(w.stacker.start(cell(1, 1), cell(10, 0), ""), Error::InvalidLocation);
  EXPECT_EQ(w.stacker.start(cell(1, 1), cell(1, 1), ""), Error::InvalidLocation);
  EXPECT_EQ(w.stacker.start(io(), cell(3, 3), ""), Error::IoNotReady);
  EXPECT_EQ(w.stacker.start(cell(1, 1), io(), ""), Error::IoNotReady);
  w.station = {true, true, "C"};
  EXPECT_EQ(w.stacker.start(cell(1, 1), io(), ""), Error::TargetOccupied);
  // Nothing moved.
  EXPECT_FALSE(w.stacker.busy());
  EXPECT_DOUBLE_EQ(w.stacker.x(), w.cfg.park_x);
  ASSERT_EQ(w.stacker.start(cell(1, 1), cell(3, 3), "A"), Error::None);
  EXPECT_EQ(w.stacker.start(cell(2, 2), cell(4, 4), ""), Error::Busy);
}

TEST(Stacker, SourceGoneOnTheWayIsFoundOnArrival)
{
  World w;
  w.rack.at(9, 0) = {true, "A"};
  ASSERT_EQ(w.stacker.start(cell(9, 0), cell(0, 9), ""), Error::None);
  w.stacker.step(0.5);
  w.rack.at(9, 0) = {};   // someone took it
  w.run();
  EXPECT_EQ(w.stacker.error(), Error::SourceEmpty);
  EXPECT_FALSE(w.stacker.carrying());
  EXPECT_NEAR(w.stacker.fork(), 0.0, 1e-9);   // never reached in
  EXPECT_EQ(w.stacker.mode(), Stacker::Mode::Idle);   // not a fault: next order may go
}

TEST(Stacker, TheRoverLeavingWithTheForksInTheBayIsAFault)
{
  World w;
  w.station = {true, true, "KLT-0101"};
  ASSERT_EQ(w.stacker.start(io(), cell(4, 4), ""), Error::None);
  // Run until the forks are well into the bay, then the rover drives off.
  for (int i = 0; i < 2000 && w.stacker.fork() > -0.3; ++i) {
    w.stacker.step(kDt);
  }
  ASSERT_LT(w.stacker.fork(), -0.3);
  w.station.rover_docked = false;
  w.run();
  EXPECT_EQ(w.stacker.error(), Error::Interlock);
  EXPECT_EQ(w.stacker.mode(), Stacker::Mode::Fault);
  // Latched: no new order before an operator resets it.
  w.rack.at(5, 5) = {true, "X"};
  EXPECT_EQ(w.stacker.start(cell(5, 5), cell(6, 6), ""), Error::Fault);
  EXPECT_TRUE(w.stacker.reset());
  // The next order first pulls the forks back in, then travels.
  ASSERT_EQ(w.stacker.start(cell(5, 5), cell(6, 6), ""), Error::None);
  w.run();
  EXPECT_EQ(w.stacker.error(), Error::None);
  EXPECT_EQ(w.rack.at(6, 6).item, "X");
}

TEST(Stacker, CanceledWithABoxOnTheForksTheNextOrderPutsItAway)
{
  World w;
  w.rack.at(0, 0) = {true, "A"};
  ASSERT_EQ(w.stacker.start(cell(0, 0), cell(9, 9), ""), Error::None);
  while (!w.stacker.carrying()) {
    w.stacker.step(kDt);
  }
  // Travelling with the box: cancel.
  for (int i = 0; i < 150; ++i) {
    w.stacker.step(kDt);
  }
  w.stacker.cancel();
  w.run();
  EXPECT_EQ(w.stacker.error(), Error::Canceled);
  EXPECT_TRUE(w.stacker.carrying());
  EXPECT_EQ(w.stacker.item(), "A");
  EXPECT_EQ(w.stacker.mode(), Stacker::Mode::Idle);
  // The box on the forks goes to the next order's target (its source is moot).
  ASSERT_EQ(w.stacker.start(cell(3, 3), cell(5, 5), "A"), Error::None);
  w.run();
  EXPECT_EQ(w.stacker.error(), Error::None);
  EXPECT_EQ(w.rack.at(5, 5).item, "A");
  EXPECT_FALSE(w.stacker.carrying());
}

TEST(Stacker, AFullRackShuffleKeepsEveryBox)
{
  // 30 orders back and forth: no box lost, none duplicated.
  World w;
  const int boxes = w.rack.fill(0.8, 3);
  int done = 0;
  for (int k = 0; k < 30; ++k) {
    Loc from{}, to{};
    bool found = false;
    for (int i = 0; i < 100 && !found; ++i) {
      const int a = (k * 37 + i * 11) % 100;
      const int b = (k * 53 + i * 7 + 13) % 100;
      if (w.rack.at(a % 10, a / 10).occupied && !w.rack.at(b % 10, b / 10).occupied) {
        from = cell(a % 10, a / 10);
        to = cell(b % 10, b / 10);
        found = true;
      }
    }
    ASSERT_TRUE(found);
    ASSERT_EQ(w.stacker.start(from, to, ""), Error::None);
    w.run();
    ASSERT_EQ(w.stacker.error(), Error::None);
    w.stacker.clear_finished();
    ++done;
  }
  EXPECT_EQ(done, 30);
  EXPECT_EQ(w.rack.occupied_count(), boxes);
}
