#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>

#include "warehouse_sim/rack_index.hpp"

using warehouse_sim::Rack;
using warehouse_sim::RackGeometry;
using warehouse_sim::RackIndex;
using warehouse_sim::TravelModel;

TEST(RackIndex, CoordinateMatrixAndDirectAddressing)
{
  Rack rack{RackGeometry{}};
  rack.fill(0.8, 5);
  RackIndex idx(rack, TravelModel{});
  ASSERT_EQ(idx.coordinates().size(), 100u);
  ASSERT_EQ(idx.occupancy().size(), 100u);
  for (int l = 0; l < 10; ++l) {
    for (int c = 0; c < 10; ++c) {
      EXPECT_DOUBLE_EQ(idx.coord(c, l).x, rack.cell_x(c));
      EXPECT_DOUBLE_EQ(idx.coord(c, l).y, rack.centre_y());
      EXPECT_DOUBLE_EQ(idx.coord(c, l).z, rack.shelf_z(l));
      EXPECT_EQ(idx.occupancy()[static_cast<size_t>(l * 10 + c)], rack.at(c, l).occupied ? 1 : 0);
      // And back: the cell under a point near it.
      int cc = -1, ll = -1;
      ASSERT_TRUE(idx.cell_at(rack.cell_x(c) + 0.2, rack.shelf_z(l) - 0.1, cc, ll));
      EXPECT_EQ(cc, c);
      EXPECT_EQ(ll, l);
    }
  }
  int c = 0, l = 0;
  EXPECT_FALSE(idx.cell_at(-0.1, 1.0, c, l));
  EXPECT_FALSE(idx.cell_at(5.1, 1.0, c, l));
  EXPECT_FALSE(idx.cell_at(1.0, 9.0, c, l));
  EXPECT_EQ(idx.count(true), rack.occupied_count());
  EXPECT_EQ(idx.count(false), 100 - rack.occupied_count());
}

TEST(RackIndex, TravelTimeIsTheSlowerAxis)
{
  TravelModel m;   // travel 2 m/s, 1 m/s^2; lift 1 m/s, 1 m/s^2
  EXPECT_NEAR(m.time(4.0, 0.0), 4.0, 1e-12);
  EXPECT_NEAR(m.time(0.0, 1.0), 2.0, 1e-12);
  EXPECT_NEAR(m.time(4.0, 1.0), 4.0, 1e-12);   // the lift is done long before
  EXPECT_NEAR(m.time(1.0, 3.0), 4.0, 1e-12);   // here the lift is the slow one
}

TEST(RackIndex, TheTreeFindsExactlyWhatLookingEverywhereFinds)
{
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> ux(-1.0, 6.0), uz(0.0, 3.8);
  for (const double ratio : {0.0, 0.02, 0.5, 0.8, 0.98, 1.0}) {
    Rack rack{RackGeometry{}};
    rack.fill(ratio, 9);
    RackIndex idx(rack, TravelModel{});
    for (int q = 0; q < 2000; ++q) {
      const double x = ux(rng), z = uz(rng);
      for (const bool want : {false, true}) {
        const auto a = idx.nearest(x, z, want);
        const auto b = idx.nearest_brute(x, z, want);
        ASSERT_EQ(a.found, b.found) << "ratio " << ratio;
        if (a.found) {
          ASSERT_EQ(a.column, b.column) << "ratio " << ratio << " at " << x << "," << z;
          ASSERT_EQ(a.level, b.level);
          ASSERT_NEAR(a.time, b.time, 1e-9);
          ASSERT_EQ(idx.occupied(a.column, a.level), want);
        }
      }
    }
  }
}

TEST(RackIndex, StaysRightAsBoxesComeAndGo)
{
  Rack rack{RackGeometry{}};
  rack.fill(0.5, 1);
  RackIndex idx(rack, TravelModel{});
  std::mt19937 rng(7);
  std::uniform_int_distribution<int> cell(0, 99);
  for (int k = 0; k < 3000; ++k) {
    const int i = cell(rng);
    const bool occ = !idx.occupied(i % 10, i / 10);
    idx.set(i % 10, i / 10, occ, occ ? "B" + std::to_string(k) : "");
    const auto a = idx.nearest(2.0, 1.5, k % 2 == 0);
    const auto b = idx.nearest_brute(2.0, 1.5, k % 2 == 0);
    ASSERT_EQ(a.found, b.found);
    if (a.found) {
      ASSERT_EQ(a.column, b.column);
      ASSERT_EQ(a.level, b.level);
    }
  }
  int occupied = 0;
  for (const auto o : idx.occupancy()) {
    occupied += o;
  }
  EXPECT_EQ(idx.count(true), occupied);
}

TEST(RackIndex, FindsABoxByItsId)
{
  Rack rack{RackGeometry{}};
  rack.fill(1.0, 1);    // KLT-0001 .. KLT-0100 in cell order
  RackIndex idx(rack, TravelModel{});
  int c = -1, l = -1;
  ASSERT_TRUE(idx.find_item("KLT-0042", c, l));
  EXPECT_EQ(rack.at(c, l).item, "KLT-0042");
  idx.set(c, l, false, "");
  EXPECT_FALSE(idx.find_item("KLT-0042", c, l));
  idx.set(7, 7, true, "KLT-0042");      // moved
  ASSERT_TRUE(idx.find_item("KLT-0042", c, l));
  EXPECT_EQ(c, 7);
  EXPECT_EQ(l, 7);
}

TEST(RackIndex, NearestFreeFromTheIoStationIsTheBottomCorner)
{
  Rack rack{RackGeometry{}};
  RackIndex idx(rack, TravelModel{});   // all free
  const auto h = idx.nearest(-0.60, 0.40, false);
  ASSERT_TRUE(h.found);
  EXPECT_EQ(h.column, 0);
  // The 0.85 m of travel takes longer than lifting to level 0 or level 1, so
  // both are as quick; the tie goes to the lower level.
  EXPECT_EQ(h.level, 0);
  EXPECT_NEAR(h.time, 2.0 * std::sqrt(0.85), 1e-9);
}

TEST(RackIndex, BigRackSpeed)
{
  // 100 x 100 cells: the tree looks at a few dozen nodes where the loop looks at 10 000.
  RackGeometry g;
  g.columns = 100;
  g.levels = 100;
  Rack rack(g);
  rack.fill(0.9, 3);
  RackIndex idx(rack, TravelModel{});
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> ux(0.0, 50.0), uz(0.0, 35.0);
  const int queries = 2000;
  std::vector<std::pair<double, double>> qs(queries);
  for (auto & q : qs) {
    q = {ux(rng), uz(rng)};
  }
  using clock = std::chrono::steady_clock;
  unsigned long visited = 0;
  auto t0 = clock::now();
  for (const auto & q : qs) {
    visited += idx.nearest(q.first, q.second, false).visited;
  }
  const double tree_us = std::chrono::duration<double, std::micro>(clock::now() - t0).count();
  t0 = clock::now();
  for (const auto & q : qs) {
    idx.nearest_brute(q.first, q.second, false);
  }
  const double brute_us = std::chrono::duration<double, std::micro>(clock::now() - t0).count();
  std::printf("  10 000 cells: tree %.2f us/query (%.0f nodes), full scan %.2f us/query\n",
    tree_us / queries, static_cast<double>(visited) / queries, brute_us / queries);
  EXPECT_LT(static_cast<double>(visited) / queries, 1000.0);
}
