#include <gtest/gtest.h>

#include "warehouse_sim/rack.hpp"

using warehouse_sim::Rack;
using warehouse_sim::RackGeometry;

TEST(Rack, GeometryOfCells)
{
  RackGeometry g;
  g.x0 = 1.0;
  Rack r(g);
  EXPECT_DOUBLE_EQ(r.cell_x(0), 1.25);
  EXPECT_DOUBLE_EQ(r.cell_x(9), 1.0 + 9.5 * 0.5);
  EXPECT_DOUBLE_EQ(r.shelf_z(0), 0.10);
  EXPECT_DOUBLE_EQ(r.shelf_z(9), 0.10 + 9 * 0.35);
  EXPECT_TRUE(r.valid(9, 9));
  EXPECT_FALSE(r.valid(10, 0));
  EXPECT_FALSE(r.valid(0, -1));
  EXPECT_THROW(r.at(10, 0), std::out_of_range);
}

TEST(Rack, FillIsReproducibleAndAboutTheRatio)
{
  Rack a{RackGeometry{}};
  Rack b{RackGeometry{}};
  const int na = a.fill(0.8, 7);
  const int nb = b.fill(0.8, 7);
  EXPECT_EQ(na, nb);
  EXPECT_EQ(na, a.occupied_count());
  EXPECT_GT(na, 65);
  EXPECT_LT(na, 95);
  for (int l = 0; l < 10; ++l) {
    for (int c = 0; c < 10; ++c) {
      EXPECT_EQ(a.at(c, l).item, b.at(c, l).item);
      EXPECT_EQ(a.at(c, l).occupied, !a.at(c, l).item.empty());
    }
  }
  EXPECT_EQ(a.fill(1.0, 1), 100);
  EXPECT_EQ(a.fill(0.0, 1), 0);
}

TEST(Rack, RejectsAnImpossibleRack)
{
  RackGeometry g;
  g.columns = 0;
  EXPECT_THROW(Rack{g}, std::invalid_argument);
}
