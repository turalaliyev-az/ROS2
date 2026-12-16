#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

#include "warehouse_sim/floor_map.hpp"

using warehouse_sim::MapSpec;
using warehouse_sim::render_floor;

TEST(FloorMap, TheRackAndItsAisleAreNoGo)
{
  const MapSpec s;
  const auto m = render_floor(s);
  EXPECT_TRUE(m.at(2.5, 0.2));       // rack
  EXPECT_TRUE(m.at(2.5, -0.3));      // the stacker's aisle
  EXPECT_TRUE(m.at(-0.6, -0.5));     // the aisle in front of the bay too
  EXPECT_TRUE(m.at(5.2, -0.3));      // past the rack's end, up to the aisle's end
}

TEST(FloorMap, TheRoverFitsTheBayBetweenItsGuides)
{
  const MapSpec s;
  const auto m = render_floor(s);
  const double x = s.floor.io_x, y = s.floor.dock_y;
  EXPECT_TRUE(m.at(x - s.bay.half_width, -1.0));     // the guides
  EXPECT_TRUE(m.at(x + s.bay.half_width, -1.0));
  // The docked rover (0.75 wide across x, 0.594 long along y) clears them and the fence.
  for (const double dx : {-0.37, 0.0, 0.37}) {
    for (const double dy : {-0.29, 0.0, 0.29}) {
      EXPECT_FALSE(m.at(x + dx, y + dy)) << dx << "," << dy;
    }
  }
}

TEST(FloorMap, StationsAndLanesAreFree)
{
  const MapSpec s;
  const auto m = render_floor(s);
  const auto & f = s.floor;
  for (double x = f.receiving_x; x <= f.dispatch_x; x += 0.1) {
    for (const double dy : {-0.38, 0.0, 0.38}) {
      EXPECT_FALSE(m.at(x, f.lane_y + dy)) << "lane at " << x;
    }
  }
  EXPECT_FALSE(m.at(f.park_x, f.park_y));
  EXPECT_FALSE(m.at(f.io_x, f.predock_y));
  // The tables are just beyond where the rover stops, outside its 30 cm stop
  // zone (nose at 0.27 m with padding).
  EXPECT_TRUE(m.at(f.receiving_x - 0.75, f.lane_y));
  EXPECT_TRUE(m.at(f.dispatch_x + 0.75, f.lane_y));
  EXPECT_FALSE(m.at(f.receiving_x - 0.27 - 0.30, f.lane_y));
  EXPECT_FALSE(m.at(f.dispatch_x + 0.27 + 0.30, f.lane_y));
}

TEST(FloorMap, WritesWhatMapServerReads)
{
  const auto m = render_floor(MapSpec{});
  char dir[] = "/tmp/warehouse_map_XXXXXX";
  const std::string prefix = std::string(mkdtemp(dir)) + "/Warehouse";
  std::string error;
  ASSERT_TRUE(warehouse_sim::write_map(m, prefix, error)) << error;
  std::ifstream pgm(prefix + ".pgm", std::ios::binary);
  std::string magic;
  int w = 0, h = 0, maxv = 0;
  pgm >> magic >> w >> h >> maxv;
  EXPECT_EQ(magic, "P5");
  EXPECT_EQ(w, m.width);
  EXPECT_EQ(h, m.height);
  pgm.get();
  std::string pixels((std::istreambuf_iterator<char>(pgm)), std::istreambuf_iterator<char>());
  EXPECT_EQ(pixels.size(), static_cast<size_t>(w * h));
  std::ifstream yaml(prefix + ".yaml");
  std::string text((std::istreambuf_iterator<char>(yaml)), std::istreambuf_iterator<char>());
  EXPECT_NE(text.find("image: Warehouse.pgm"), std::string::npos);
  EXPECT_NE(text.find("origin: [-4.2, -3.6, 0]"), std::string::npos);
}

TEST(FloorMap, RaysMeetTheBayExactly)
{
  const MapSpec s;
  const auto solids = warehouse_sim::floor_rects(s);
  const double x = s.floor.io_x, y = s.floor.dock_y;
  const double inner = s.bay.half_width - s.bay.wall / 2.0;   // a guide's inner face
  EXPECT_NEAR(warehouse_sim::cast_ray(solids, x, y, M_PI, 12.0), inner, 1e-9);
  EXPECT_NEAR(warehouse_sim::cast_ray(solids, x, y, 0.0, 12.0), inner, 1e-9);
  EXPECT_NEAR(warehouse_sim::cast_ray(solids, x, y, M_PI / 2.0, 12.0), s.bay.fence_y - y, 1e-9);
  // Slanted: to the left guide's face, 0.2 m further along.
  const double a = std::atan2(0.2, -inner);
  EXPECT_NEAR(warehouse_sim::cast_ray(solids, x, y, a, 12.0), std::hypot(inner, 0.2), 1e-9);
  // Nothing within reach; a ray starting inside a solid does not see that one.
  EXPECT_LT(warehouse_sim::cast_ray(solids, x, y, M_PI, 0.3), 0.0);
  EXPECT_GT(warehouse_sim::cast_ray(solids, 2.5, 0.2, -M_PI / 2.0, 12.0), 2.0);
}
