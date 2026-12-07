#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "rover_warehouse/bay_fit.hpp"

using rover_warehouse::BayGeometry;
using rover_warehouse::compose;
using rover_warehouse::fit_bay;
using rover_warehouse::Point2;
using rover_warehouse::Pose2;

namespace
{

// Points the lidar sees on the guides' inner faces and the fence face, for a
// bay at `bay` (in the rover's frame), every ~1.5 cm with +-1 cm of noise.
std::vector<Point2> scan(const Pose2 & bay, const BayGeometry & g, double width_scale = 1.0,
  bool fence = true, unsigned seed = 1)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> noise(-0.01, 0.01);
  std::vector<Point2> pts;
  auto add = [&](double x, double y) {
      const Pose2 p = compose(bay, Pose2{x, y, 0.0});
      pts.push_back(Point2{p.x + noise(rng), p.y + noise(rng)});
    };
  const double gy = g.guide_y * width_scale;
  for (double x = g.guide_from; x < g.guide_to; x += 0.015) {
    add(x, gy);
    add(x, -gy);
  }
  if (fence) {
    for (double y = -gy; y <= gy; y += 0.015) {
      add(g.guide_to, y);
    }
  }
  // Clutter elsewhere: the lane, a pillar.
  for (double x = -3.0; x < 3.0; x += 0.05) {
    add(x, -2.0);
  }
  return pts;
}

void expect_near(const Pose2 & got, const Pose2 & want, double pos, double ang)
{
  EXPECT_NEAR(got.x, want.x, pos);
  EXPECT_NEAR(got.y, want.y, pos);
  EXPECT_NEAR(std::remainder(got.yaw - want.yaw, 2.0 * M_PI), 0.0, ang);
}

}  // namespace

TEST(BayFit, FromTheStagingPoseDespiteALocalisationError)
{
  const BayGeometry g;
  const Pose2 truth{0.85, 0.03, 0.05};                         // the bay ahead of the rover
  const Pose2 amcl = compose(truth, Pose2{0.07, -0.06, -0.06});   // what the map says
  const auto r = fit_bay(scan(truth, g), amcl, g);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_TRUE(r.longitudinal);
  expect_near(r.dock, truth, 0.01, 0.01);
}

TEST(BayFit, DockedBetweenTheGuides)
{
  const BayGeometry g;
  const Pose2 truth{0.01, -0.005, 0.01};
  const auto r = fit_bay(scan(truth, g, 1.0, true, 7), Pose2{}, g);
  ASSERT_TRUE(r.ok) << r.why;
  expect_near(r.dock, truth, 0.008, 0.008);
}

TEST(BayFit, WithoutTheFenceOnlyAlongTheBayStaysAsExpected)
{
  const BayGeometry g;
  const Pose2 truth{0.6, 0.02, -0.03};
  const Pose2 amcl = compose(truth, Pose2{0.05, 0.04, 0.03});
  const auto r = fit_bay(scan(truth, g, 1.0, false), amcl, g);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_FALSE(r.longitudinal);
  // Across the bay and its heading come from the guides all the same.
  const Pose2 rel = compose(rover_warehouse::inverse(truth), r.dock);
  EXPECT_NEAR(rel.y, 0.0, 0.01);
  EXPECT_NEAR(rel.yaw, 0.0, 0.01);
  EXPECT_NEAR(rel.x, 0.05, 0.02);   // the map's error, along the bay
}

TEST(BayFit, RefusesSomethingThatIsNotTheBay)
{
  const BayGeometry g;
  const Pose2 truth{0.85, 0.0, 0.0};
  // Walls 13 cm and 7 cm too close together, 7 cm too far apart: not the bay.
  for (const double scale : {0.85, 0.92, 1.08}) {
    const auto r = fit_bay(scan(truth, g, scale), truth, g);
    EXPECT_FALSE(r.ok) << scale;
  }
  auto r = fit_bay(std::vector<Point2>{{1.0, 0.4}, {1.1, 0.4}}, truth, g);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.why, "no two walls the bay's width apart in view");
}

TEST(BayFit, FindsTheBayWithTheMapWellOff)
{
  // AMCL up to ~30 cm and 0.2 rad off: the coarse search still finds the bay.
  const BayGeometry g;
  const Pose2 truth{1.25, 0.0, 0.0};   // from the staging pose
  const Pose2 errors[] = {{0.0, 0.22, 0.0}, {0.25, 0.0, 0.0}, {-0.2, -0.18, 0.15},
    {0.1, 0.25, -0.17}};
  unsigned seed = 3;
  for (const Pose2 & e : errors) {
    const auto r = fit_bay(scan(truth, g, 1.0, true, seed++), compose(truth, e), g);
    ASSERT_TRUE(r.ok) << r.why << " for an error of " << e.x << ", " << e.y << ", " << e.yaw;
    EXPECT_TRUE(r.longitudinal);
    expect_near(r.dock, truth, 0.01, 0.01);
  }
}
