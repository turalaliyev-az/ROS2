#include <gtest/gtest.h>

#include <cmath>

#include "warehouse_sim/axis.hpp"

using warehouse_sim::Axis;

namespace
{
constexpr double kDt = 0.01;

// Run until done; returns the time taken and checks the limits on the way.
double run(Axis & a, double vmax, double amax, double limit_s = 60.0)
{
  double t = 0.0;
  double v_prev = a.velocity();
  while (!a.done() && t < limit_s) {
    a.step(kDt);
    t += kDt;
    EXPECT_LE(std::abs(a.velocity()), vmax + 1e-9);
    // One step may brake up to 2 amax (stopping on the target at a crawl).
    EXPECT_LE(std::abs(a.velocity() - v_prev), 2.0 * amax * kDt + 1e-9);
    v_prev = a.velocity();
  }
  return t;
}
}  // namespace

TEST(Axis, LongMoveIsTrapezoidalAndExact)
{
  Axis a(2.0, 1.0, 0.0);
  a.set_target(5.0);
  const double t = run(a, 2.0, 1.0);
  EXPECT_DOUBLE_EQ(a.position(), 5.0);
  EXPECT_DOUBLE_EQ(a.velocity(), 0.0);
  EXPECT_NEAR(t, Axis::move_time(5.0, 2.0, 1.0), 0.1);   // 4.5 s
}

TEST(Axis, ShortMoveIsATriangle)
{
  Axis a(2.0, 1.0, 1.0);
  a.set_target(0.5);
  const double t = run(a, 2.0, 1.0);
  EXPECT_DOUBLE_EQ(a.position(), 0.5);
  EXPECT_NEAR(t, Axis::move_time(0.5, 2.0, 1.0), 0.08);  // 1.41 s, never reaching 2 m/s
}

TEST(Axis, MoveTimeFormula)
{
  EXPECT_NEAR(Axis::move_time(5.0, 2.0, 1.0), 4.5, 1e-12);
  EXPECT_NEAR(Axis::move_time(4.0, 2.0, 1.0), 4.0, 1e-12);   // exactly up and down
  EXPECT_NEAR(Axis::move_time(1.0, 2.0, 1.0), 2.0, 1e-12);
  EXPECT_NEAR(Axis::move_time(0.0, 2.0, 1.0), 0.0, 1e-12);
}

TEST(Axis, StopBrakesAtFullDeceleration)
{
  Axis a(2.0, 1.0, 0.0);
  a.set_target(10.0);
  for (int i = 0; i < 300; ++i) {
    a.step(kDt);    // 3 s: at 2 m/s
  }
  ASSERT_NEAR(a.velocity(), 2.0, 1e-6);
  const double at = a.position();
  a.stop();
  const double t = run(a, 2.0, 1.0);
  EXPECT_NEAR(a.position() - at, 2.0, 0.03);   // v^2 / 2a
  EXPECT_NEAR(t, 2.0, 0.08);                   // v / a, plus a few 10 ms steps
}

TEST(Axis, TargetBehindAFastAxisIsReachedWithoutJumps)
{
  Axis a(2.0, 1.0, 0.0);
  a.set_target(10.0);
  for (int i = 0; i < 300; ++i) {
    a.step(kDt);
  }
  a.set_target(a.position() - 1.0);   // behind it while doing 2 m/s
  run(a, 2.0, 1.0);
  EXPECT_NEAR(a.position(), a.target(), 1e-9);
}

TEST(Axis, RejectsNonsenseLimits)
{
  EXPECT_THROW(Axis(0.0, 1.0), std::invalid_argument);
  EXPECT_THROW(Axis(1.0, -1.0), std::invalid_argument);
}
