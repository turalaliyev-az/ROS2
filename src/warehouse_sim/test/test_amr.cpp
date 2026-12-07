#include <gtest/gtest.h>

#include <cmath>

#include "warehouse_sim/amr.hpp"
#include "warehouse_sim/route_graph.hpp"

using warehouse_sim::Amr;
using warehouse_sim::AmrConfig;
using warehouse_sim::FloorLayout;
using warehouse_sim::make_floor;
using warehouse_sim::RouteGraph;

namespace
{
constexpr double kDt = 0.01;

struct DriveStats
{
  double t = 0.0;
  double max_v = 0.0;
  double min_v = 0.0;
  double dock_max_v = 0.0;    // on the bay's edges
  int gates = 0;
};

// Drive until the order ends, granting every gate (the bay is free).
DriveStats drive(Amr & amr, const RouteGraph & g, bool grant = true, double limit_s = 300.0)
{
  DriveStats r;
  while (!amr.finished() && r.t < limit_s) {
    if (amr.gate() != nullptr) {
      ++r.gates;
      if (!grant) {
        break;
      }
      amr.grant();
    }
    amr.step(kDt);
    r.t += kDt;
    r.max_v = std::max(r.max_v, amr.v());
    r.min_v = std::min(r.min_v, amr.v());
    const auto & route = amr.route();
    if (amr.route_index() < route.size() && route[amr.route_index()].gated) {
      r.dock_max_v = std::max(r.dock_max_v, std::abs(amr.v()));
    }
  }
  (void)g;
  return r;
}
}  // namespace

TEST(RouteGraph, QuickestRouteThroughTheFloor)
{
  const RouteGraph g = make_floor(FloorLayout{});
  const auto steps = g.route(g.find("receiving"), g.find("io"));
  ASSERT_EQ(steps.size(), 4u);   // receiving -> j_park -> j_io -> predock -> io
  EXPECT_TRUE(steps.back().gated);
  EXPECT_FALSE(steps.back().reverse);
  EXPECT_NEAR(steps.back().max_speed, FloorLayout{}.dock_speed, 1e-12);
  const auto out = g.route(g.find("io"), g.find("dispatch"));
  ASSERT_GE(out.size(), 3u);
  EXPECT_TRUE(out.front().gated);
  EXPECT_TRUE(out.front().reverse);  // backs out of the bay
  EXPECT_TRUE(g.route(g.find("io"), g.find("io")).empty());
  EXPECT_TRUE(g.route(g.find("io"), -1).empty());
}

TEST(Amr, ReceivingToTheBayWaitsAtTheGateAndDocks)
{
  const RouteGraph g = make_floor(FloorLayout{});
  Amr amr(g, AmrConfig{}, "receiving");
  std::string why;
  ASSERT_TRUE(amr.go("io", why)) << why;
  // Without leave it stops in front of the bay and waits there.
  DriveStats first = drive(amr, g, false);
  EXPECT_EQ(amr.mode(), Amr::Mode::Waiting);
  EXPECT_EQ(amr.node(), "predock");
  EXPECT_NEAR(amr.y(), FloorLayout{}.predock_y, 1e-9);
  EXPECT_EQ(first.gates, 1);
  // With leave it goes in, slowly.
  DriveStats rest = drive(amr, g);
  EXPECT_TRUE(amr.finished());
  EXPECT_EQ(amr.mode(), Amr::Mode::Docked);
  EXPECT_NEAR(amr.x(), FloorLayout{}.io_x, 1e-9);
  EXPECT_NEAR(amr.y(), FloorLayout{}.dock_y, 1e-9);
  EXPECT_NEAR(amr.yaw(), M_PI / 2.0, 1e-6);
  EXPECT_LE(rest.dock_max_v, FloorLayout{}.dock_speed + 1e-9);
  EXPECT_LE(first.max_v, FloorLayout{}.lane_speed + 1e-9);
  EXPECT_GT(first.t + rest.t, 10.0);
}

TEST(Amr, LeavesTheBayBackwardsThenDrivesToDispatch)
{
  const RouteGraph g = make_floor(FloorLayout{});
  Amr amr(g, AmrConfig{}, "io");
  ASSERT_EQ(amr.mode(), Amr::Mode::Docked);
  std::string why;
  ASSERT_TRUE(amr.go("dispatch", why));
  ASSERT_NE(amr.gate(), nullptr);          // undocking needs leave first
  EXPECT_TRUE(amr.gate()->reverse);
  DriveStats r = drive(amr, g);
  EXPECT_TRUE(amr.finished());
  EXPECT_EQ(amr.node(), "dispatch");
  EXPECT_LT(r.min_v, -0.05);               // it did back out
  EXPECT_GE(r.min_v, -FloorLayout{}.dock_speed - 1e-9);
  EXPECT_NEAR(amr.yaw(), 0.0, 1e-6);       // faces east at dispatch
  EXPECT_EQ(amr.mode(), Amr::Mode::Idle);
}

TEST(Amr, StopRequestsAreHonouredAtTheNextNode)
{
  const RouteGraph g = make_floor(FloorLayout{});
  Amr amr(g, AmrConfig{}, "receiving");
  std::string why;
  ASSERT_TRUE(amr.go("dispatch", why));
  for (int i = 0; i < 300; ++i) {
    amr.step(kDt);   // on the first edge
  }
  amr.cancel();
  drive(amr, g);
  EXPECT_TRUE(amr.canceled());
  EXPECT_EQ(amr.node(), "j_park");          // the next node, not halfway along
  EXPECT_FALSE(amr.busy());
  EXPECT_FALSE(amr.go("nowhere", why));
  EXPECT_TRUE(amr.go("dispatch", why));    // and goes on from there
  drive(amr, g);
  EXPECT_EQ(amr.node(), "dispatch");
}

TEST(Amr, AlreadyThereJustFacesTheStation)
{
  const RouteGraph g = make_floor(FloorLayout{});
  Amr amr(g, AmrConfig{}, "park");
  std::string why;
  ASSERT_TRUE(amr.go("park", why));
  drive(amr, g);
  EXPECT_TRUE(amr.finished());
  EXPECT_NEAR(amr.yaw(), M_PI / 2.0, 1e-6);
}
