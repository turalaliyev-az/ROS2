#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "rover_localization/scan_match.hpp"
#include "world.hpp"

using rover_localization::LikelihoodField;
using rover_localization::MatchConfig;
using rover_localization::Pose2;
using rover_localization::match_scan;
using rover_localization::squared_distance_transform;
using rover_localization::test::World;

namespace
{

// A room with things in it that pin a fit down in every direction.
World room()
{
  World w(10.0, 8.0);
  w.walls();
  w.box(2.0, 1.0, 2.4, 3.0);    // a partition
  w.box(5.0, 3.5, 5.5, 4.0);    // a pillar
  w.box(6.5, 0.0, 8.5, 0.3);    // a counter by the wall
  return w;
}

LikelihoodField field_of(const World & w)
{
  LikelihoodField f;
  f.build(w.info, w.cells, 0.05, 0.5);
  return f;
}

double deg(double a) {return a * 180.0 / M_PI;}

}  // namespace

TEST(DistanceTransform, ExactAgainstBruteForce)
{
  const int w = 23, h = 17;
  std::mt19937 rng(3);
  std::vector<std::uint8_t> occ(w * h, 0);
  for (int k = 0; k < 12; ++k) {
    occ[rng() % occ.size()] = 1;
  }
  const auto d2 = squared_distance_transform(occ, w, h);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      double best = 1e18;
      for (int j = 0; j < h; ++j) {
        for (int i = 0; i < w; ++i) {
          if (occ[j * w + i]) {
            best = std::min(best, double((x - i) * (x - i) + (y - j) * (y - j)));
          }
        }
      }
      EXPECT_DOUBLE_EQ(d2[y * w + x], best) << x << "," << y;
    }
  }
}

TEST(ScanMatch, FindsTheRobotWhereAmclIsOff)
{
  const World w = room();
  const LikelihoodField f = field_of(w);
  const Pose2 truth{4.0, 2.0, 0.4};
  const auto pts = w.points(truth);
  const auto m = match_scan(f, pts, {truth.x + 0.22, truth.y - 0.17, truth.yaw + 0.06},
                            MatchConfig{});
  EXPECT_TRUE(m.trusted) << "on walls " << m.hit_ratio << ", pinned " << m.weakest_drop;
  EXPECT_NEAR(m.pose.x, truth.x, 0.02);
  EXPECT_NEAR(m.pose.y, truth.y, 0.02);
  EXPECT_NEAR(deg(m.pose.yaw), deg(truth.yaw), 0.5);
  EXPECT_LT(m.hint_hit_ratio, 0.3);
}

TEST(ScanMatch, NewThingsInTheHallDoNotPullTheFit)
{
  const World map = room();
  World hall = room();           // boxes brought in since the map was made
  hall.box(3.0, 0.5, 3.6, 0.9);
  hall.box(4.6, 2.6, 5.0, 3.0);
  hall.box(3.2, 3.0, 3.5, 3.6);
  hall.box(6.0, 1.2, 6.8, 1.6);
  hall.box(1.0, 4.0, 1.6, 4.5);
  const LikelihoodField f = field_of(map);
  const Pose2 truth{4.0, 2.0, 0.4};
  const auto m = match_scan(f, hall.points(truth), {truth.x - 0.15, truth.y + 0.1, truth.yaw},
                            MatchConfig{});
  EXPECT_TRUE(m.trusted) << "on walls " << m.hit_ratio << ", pinned " << m.weakest_drop;
  EXPECT_NEAR(m.pose.x, truth.x, 0.03);
  EXPECT_NEAR(m.pose.y, truth.y, 0.03);
  EXPECT_NEAR(deg(m.pose.yaw), deg(truth.yaw), 1.0);
}

TEST(ScanMatch, ALongCorridorIsNotTrusted)
{
  World w(30.0, 2.0);            // nothing along it but its two walls
  w.box(-1.0, -2.0, 29.0, -1.9);
  w.box(-1.0, -0.1, 29.0, 0.0);
  const LikelihoodField f = field_of(w);
  const Pose2 truth{14.0, -1.0, 0.0};
  const auto m = match_scan(f, w.points(truth), {14.2, -1.0, 0.0}, MatchConfig{});
  EXPECT_FALSE(m.trusted) << "pinned " << m.weakest_drop;
  EXPECT_LT(m.weakest_drop, 0.1);
}

TEST(ScanMatch, FartherOffThanTheWindowIsNotTrusted)
{
  const World w = room();
  const LikelihoodField f = field_of(w);
  const Pose2 truth{4.0, 2.0, 0.4};
  const auto m = match_scan(f, w.points(truth), {truth.x + 0.9, truth.y, truth.yaw},
                            MatchConfig{});
  EXPECT_FALSE(m.trusted);
}

TEST(ScanMatch, AScanThatFitsNothingIsNotTrusted)
{
  const World map = room();
  World other(10.0, 8.0);        // another room altogether
  other.walls();
  other.box(1.0, 5.0, 4.0, 5.3);
  other.box(7.0, 2.0, 7.3, 6.0);
  const LikelihoodField f = field_of(map);
  const Pose2 at{4.0, 2.0, 0.0};
  const auto m = match_scan(f, other.points({5.5, 3.0, 1.0}), at, MatchConfig{});
  EXPECT_FALSE(m.trusted) << "on walls " << m.hit_ratio;
}
