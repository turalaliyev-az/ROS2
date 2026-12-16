#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rover_depth/front_stop.hpp"

using rover_depth::FrontStopRule;
using rover_depth::FrontZone;
using rover_depth::parse_footprint;
using rover_depth::Point2;
using rover_depth::Shape;
using Commands = std::vector<std::pair<double, double>>;

namespace
{

// The real rover (diff2, 2026-12-10): 0.54 x 0.68 m about its axle.
const char * kFootprint = "[[0.27,0.34],[0.27,-0.34],[-0.27,-0.34],[-0.27,0.34]]";
constexpr double kLength = 0.30;
constexpr double kMargin = 0.05;

bool inside(const Shape & shape, double x, double y)
{
  bool in = false;
  for (std::size_t i = 0, j = shape.size() - 1; i < shape.size(); j = i++) {
    const Point2 & a = shape[i];
    const Point2 & b = shape[j];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) {
      in = !in;
    }
  }
  return in;
}

// How far from the turning point (0, v/w) the body reaches, margin included.
double reach(const Shape & footprint, double r)
{
  double most = 0.0;
  for (const Point2 & p : footprint) {
    most = std::max(most, std::hypot(p.x, p.y - r));
  }
  return most + kMargin;
}

}  // namespace

TEST(FrontStop, OnDrivingForwardAndStandingOffBackingAwayOrTurning)
{
  const FrontStopRule rule;
  EXPECT_TRUE(rule.on(0.3, 0.0, false));     // forward: the zone stops it short of things
  EXPECT_TRUE(rule.on(0.1, 0.4, false));     // forward in a curve too
  EXPECT_TRUE(rule.on(0.0, 0.0, false));     // standing: no harm in it
  EXPECT_FALSE(rule.on(-0.1, 0.0, false));   // backing away from what stopped it
  EXPECT_FALSE(rule.on(0.0, 0.5, false));    // turning away from it on the spot
  EXPECT_FALSE(rule.on(0.0, -0.5, false));
  EXPECT_TRUE(rule.on(0.0, 0.02, false));    // a controller's tiny correction is not a turn
  EXPECT_FALSE(rule.on(0.3, 0.0, true));     // held off: docking in a bay
}

TEST(FrontZone, ReadsNav2FootprintStrings)
{
  const Shape fp = parse_footprint("[[0.27, 0.34], [0.27,-0.34],[-0.27,-0.34], [-0.27,0.34]]");
  ASSERT_EQ(fp.size(), 4u);
  EXPECT_DOUBLE_EQ(fp[1].x, 0.27);
  EXPECT_DOUBLE_EQ(fp[1].y, -0.34);
  EXPECT_THROW(parse_footprint(""), std::invalid_argument);
  EXPECT_THROW(parse_footprint("[[1,2],[3,4],[5]]"), std::invalid_argument);
  EXPECT_THROW(parse_footprint("[[1,2],[3,4],[5,x]]"), std::invalid_argument);
}

TEST(FrontZone, RefusesShapesItCannotWorkWith)
{
  EXPECT_THROW(FrontZone(parse_footprint("[[-0.1,0.3],[-0.1,-0.3],[-0.5,0]]"), kLength),
    std::invalid_argument);   // all behind the axle: no nose
  EXPECT_THROW(FrontZone(parse_footprint(kFootprint), 0.0), std::invalid_argument);
}

TEST(FrontZone, StraightAheadItIsTheWholeStrip)
{
  const FrontZone zone(parse_footprint(kFootprint), kLength, kMargin);
  EXPECT_DOUBLE_EQ(zone.nose(), 0.27);
  EXPECT_DOUBLE_EQ(zone.side(), 0.34);
  // Straight, backing, standing, turning on the spot, the gentlest curves.
  for (auto [v, w] : Commands{{0.3, 0.0}, {-0.2, 0.5}, {0.0, 0.5}, {0.0, 0.0}, {0.3, 0.01},
      {0.3, 0.1}})
  {
    EXPECT_FALSE(zone.radius(v, w)) << v << " " << w;
    const Shape s = zone.shape(v, w);
    ASSERT_EQ(s.size(), 4u) << v << " " << w;
    double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
    for (const Point2 & p : s) {
      x0 = std::min(x0, p.x);
      x1 = std::max(x1, p.x);
      y0 = std::min(y0, p.y);
      y1 = std::max(y1, p.y);
    }
    EXPECT_DOUBLE_EQ(x0, 0.27);
    EXPECT_DOUBLE_EQ(x1, 0.27 + kLength);
    EXPECT_DOUBLE_EQ(y0, -0.34);
    EXPECT_DOUBLE_EQ(y1, 0.34);
  }
}

TEST(FrontZone, CutsForTheCommandsRadiusRoundedStraighter)
{
  const FrontZone zone(parse_footprint(kFootprint), kLength, kMargin);
  for (auto [v, w] : Commands{{0.2, 0.5}, {0.05, 0.5}, {0.45, 0.2}, {0.3, -0.4}, {0.01, -0.6}}) {
    const auto r = zone.radius(v, w);
    ASSERT_TRUE(r) << v << " " << w;
    EXPECT_GE(std::abs(*r), std::abs(v / w));          // never tighter than commanded
    EXPECT_LT(std::abs(*r), 1.25 * std::abs(v / w) + 1e-9);
    EXPECT_EQ(*r > 0.0, w > 0.0);
  }
  // A curve held steady (give or take the controller's jitter) is one shape.
  EXPECT_EQ(zone.radius(0.2, 0.5), zone.radius(0.202, 0.5));
}

TEST(FrontZone, InALeftCurveTheOuterFarCornerGoes)
{
  const FrontZone zone(parse_footprint(kFootprint), kLength, kMargin);
  const Shape s = zone.shape(0.2, 0.5);   // turning about (0, 0.4)
  EXPECT_FALSE(inside(s, 0.56, -0.33));   // far right: the body never gets there
  EXPECT_TRUE(inside(s, 0.56, 0.33));     // far left: it does
  EXPECT_TRUE(inside(s, 0.56, 0.0));      // straight ahead: kept
  EXPECT_TRUE(inside(s, 0.28, -0.33));    // right at the nose: kept
  EXPECT_TRUE(inside(s, 0.28, 0.33));
}

TEST(FrontZone, NeverCutsWhatTheBodyCanReach)
{
  // Over the whole strip, for curves both ways from gentle to tighter than
  // the body is wide: kept exactly where the body (plus margin) can reach,
  // give or take the 64-gon's few millimetres outside the circle.
  const Shape fp = parse_footprint(kFootprint);
  const FrontZone zone(fp, kLength, kMargin);
  for (auto [v, w] : Commands{{0.4, 0.1}, {0.3, 0.3}, {0.2, 0.5}, {0.1, 0.6}, {0.05, 0.5},
      {0.2, -0.5}, {0.05, -0.5}, {0.45, -0.2}})
  {
    const Shape s = zone.shape(v, w);
    ASSERT_GE(s.size(), 3u);
    // Reachable on the arc commanded: kept. Out of reach on the (straighter)
    // arc it was cut for: gone.
    const double r = v / w, cut = zone.radius(v, w).value_or(1e9);
    const double most = reach(fp, r), most_cut = reach(fp, cut);
    for (double x = 0.2705; x < 0.27 + kLength; x += 0.01) {
      for (double y = -0.3395; y < 0.34; y += 0.01) {
        if (std::hypot(x, y - r) <= most) {
          EXPECT_TRUE(inside(s, x, y)) << "cut a reachable point (" << x << ", " << y <<
            ") for v=" << v << " w=" << w;
        } else if (std::hypot(x, y - cut) > most_cut + 0.005) {
          EXPECT_FALSE(inside(s, x, y)) << "kept (" << x << ", " << y << ") for v=" << v <<
            " w=" << w;
        }
      }
    }
  }
}

TEST(FrontZone, RightCurvesMirrorLeftOnes)
{
  const FrontZone zone(parse_footprint(kFootprint), kLength, kMargin);
  const Shape left = zone.shape(0.2, 0.5), right = zone.shape(0.2, -0.5);
  for (double x = 0.2705; x < 0.57; x += 0.01) {
    for (double y = -0.3395; y < 0.34; y += 0.01) {
      EXPECT_EQ(inside(left, x, y), inside(right, x, -y)) << x << ", " << y;
    }
  }
}

TEST(FrontZone, TurningAboutAPointInsideTheBodyKeepsTheNose)
{
  // v/w = 0.08 m: the turning point is under the robot. The body sweeps a
  // disk of ~0.55 m; the strip's far edge mostly lies beyond it.
  const FrontZone zone(parse_footprint(kFootprint), kLength, kMargin);
  const Shape s = zone.shape(0.04, 0.5);
  ASSERT_GE(s.size(), 3u);
  EXPECT_TRUE(inside(s, 0.28, 0.0));
  EXPECT_TRUE(inside(s, 0.28, -0.33));
  EXPECT_TRUE(inside(s, 0.28, 0.33));
  EXPECT_FALSE(inside(s, 0.56, -0.33));
  EXPECT_FALSE(inside(s, 0.565, 0.0));
}
