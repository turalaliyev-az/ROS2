#include <gtest/gtest.h>

#include <cmath>

#include "rover_tracks/line.hpp"

using rover_tracks::Corridor;
using rover_tracks::Line;
using rover_tracks::Point;

namespace
{

/// A line through `corners` with a point every 0.2 m, as recorded.
Line driven(const Line & corners)
{
  Line out{corners.front()};
  for (std::size_t k = 1; k < corners.size(); ++k) {
    const double d = rover_tracks::distance(corners[k - 1], corners[k]);
    const int n = static_cast<int>(std::ceil(d / 0.2));
    for (int i = 1; i <= n; ++i) {
      const double t = static_cast<double>(i) / n;
      out.push_back({corners[k - 1].x + t * (corners[k].x - corners[k - 1].x),
          corners[k - 1].y + t * (corners[k].y - corners[k - 1].y)});
    }
  }
  return out;
}

double far_end(const Line & l, double x)
{
  double best = 0.0;
  for (const Point & p : l) {
    best = std::max(best, p.x - x);
  }
  return best;
}

}  // namespace

TEST(Line, length_and_the_place_on_it)
{
  const Line l{{0, 0}, {4, 0}, {4, 3}};
  EXPECT_DOUBLE_EQ(rover_tracks::length(l), 7.0);
  const auto n = rover_tracks::nearest(l, {4.5, 1.0});
  EXPECT_NEAR(n.along, 5.0, 1e-9);
  EXPECT_NEAR(n.distance, 0.5, 1e-9);
}

TEST(Line, what_is_left_of_it)
{
  const Line l{{0, 0}, {4, 0}, {4, 3}};
  EXPECT_NEAR(rover_tracks::length(rover_tracks::rest(l, 1.5)), 5.5, 1e-9);
  EXPECT_NEAR(rover_tracks::rest(l, 1.5).front().x, 1.5, 1e-9);
  EXPECT_NEAR(rover_tracks::length(rover_tracks::rest(l, 100.0)), 0.3, 1e-9);
  EXPECT_EQ(rover_tracks::rest(l, 0.0).size(), 3U);
}

TEST(Line, simplified_stays_within_the_tolerance)
{
  Line l;
  for (int k = 0; k <= 100; ++k) {
    l.push_back({0.2 * k, std::sin(0.1 * k)});
  }
  const Line s = rover_tracks::simplified(l, 0.03);
  EXPECT_LT(s.size(), 25U);
  for (const Point & p : l) {
    EXPECT_LE(rover_tracks::nearest(s, p).distance, 0.03 + 1e-9);
  }
}

TEST(Line, headings_at_both_ends)
{
  const Line l = driven({{0, 0}, {4, 0}, {4, 3}});
  EXPECT_NEAR(rover_tracks::start_heading(l), 0.0, 1e-9);
  EXPECT_NEAR(rover_tracks::end_heading(l), M_PI / 2, 1e-9);
}

TEST(Sections, a_way_from_a_to_b_stays_whole)
{
  // Corners, a zigzag, a gentle U with room between: nothing comes back to itself.
  EXPECT_EQ(rover_tracks::sections(driven({{0, 0}, {4, 0}, {4, 3}, {9, 3}}), 2.1, 3.0).size(), 1U);
  EXPECT_EQ(rover_tracks::sections(driven({{0, 0}, {10, 0}, {10, 5}, {0, 5}}), 2.1, 3.0).size(),
            1U);
}

TEST(Sections, out_and_back_is_cut_where_it_turned)
{
  const auto parts = rover_tracks::sections(driven({{0, 0}, {10, 0}, {0, 0}}), 2.1, 3.0);
  ASSERT_EQ(parts.size(), 2U);
  EXPECT_NEAR(parts[0].back().x, 10.0, 0.25);   // it is driven to the far end
  EXPECT_NEAR(parts[1].back().x, 0.0, 1e-9);
}

TEST(Sections, back_along_the_next_aisle_too)
{
  const auto parts =
    rover_tracks::sections(driven({{0, 0}, {10, 0}, {10, 1.5}, {0, 1.5}}), 2.1, 3.0);
  ASSERT_EQ(parts.size(), 2U);
  EXPECT_NEAR(far_end(parts[0], 0.0), 10.0, 0.05);
  double sum = 0.0;
  for (const auto & p : parts) {
    sum += rover_tracks::length(p);
    EXPECT_GE(p.size(), 2U);
  }
  EXPECT_NEAR(sum, 21.5, 1e-6);
}

TEST(Sections, a_round_is_cut_across_from_its_start)
{
  Line l;
  for (int k = 0; k <= 200; ++k) {
    const double a = 2.0 * M_PI * k / 200.0;
    l.push_back({5.0 * std::cos(a), 5.0 * std::sin(a)});
  }
  const auto parts = rover_tracks::sections(l, 2.1, 3.0);
  ASSERT_EQ(parts.size(), 2U);
  EXPECT_NEAR(parts[0].back().x, -5.0, 0.2);
}

TEST(Sections, twice_round_ends_and_every_part_is_free_of_itself)
{
  Line l;
  for (int k = 0; k <= 400; ++k) {
    const double a = 2.0 * M_PI * k / 200.0;
    l.push_back({4.0 * std::cos(a), 3.0 * std::sin(a)});
  }
  const auto parts = rover_tracks::sections(l, 2.1, 3.0);
  double sum = 0.0;
  for (const auto & p : parts) {
    sum += rover_tracks::length(p);
    EXPECT_EQ(rover_tracks::sections(p, 2.1, 3.0).size(), 1U);
  }
  EXPECT_NEAR(sum, rover_tracks::length(l), 1e-6);
}

TEST(Corridor, each_side_has_its_own_width)
{
  const Corridor c{{{0, 0}, {10, 0}}, 1.0, 2.0};   // going +x: left is +y
  EXPECT_TRUE(rover_tracks::holds(c, {5.0, 0.95}));
  EXPECT_FALSE(rover_tracks::holds(c, {5.0, 1.05}));
  EXPECT_TRUE(rover_tracks::holds(c, {5.0, -1.95}));
  EXPECT_FALSE(rover_tracks::holds(c, {5.0, -2.05}));
  EXPECT_TRUE(rover_tracks::holds(c, {10.6, 0.6}));    // round ends
  EXPECT_FALSE(rover_tracks::holds(c, {10.8, 0.8}));
  EXPECT_TRUE(rover_tracks::holds(c, {-0.6, 0.6}));
  EXPECT_TRUE(rover_tracks::holds(c, {-1.0, -1.0}));
}

TEST(Corridor, a_corner_does_not_widen_the_narrow_side)
{
  // East, then south (a right turn): the outside of the corner is on the left.
  const Corridor c{{{0, 0}, {5, 0}, {5, -5}}, 0.6, 3.0};
  EXPECT_TRUE(rover_tracks::holds(c, {5.3, 0.3}));
  EXPECT_FALSE(rover_tracks::holds(c, {6.0, -0.5}));
  EXPECT_FALSE(rover_tracks::holds(c, {6.0, 1.0}));
  EXPECT_TRUE(rover_tracks::holds(c, {3.0, -2.0}));
}

TEST(Corridor, a_place_said_twice_changes_nothing)
{
  const Corridor c{{{0, 0}, {5, 0}, {5, 0}, {10, 0}}, 1.0, 1.0};
  EXPECT_TRUE(rover_tracks::holds(c, {5.0, 0.9}));
  EXPECT_FALSE(rover_tracks::holds(c, {5.0, 1.1}));
}

TEST(Corridor, its_cells_are_the_places_it_holds)
{
  const Corridor c{driven({{1, 1}, {6, 1}, {6, 4}, {3, 5}}), 0.7, 1.2};
  const rover_tracks::Raster r{-1.0, -1.0, 0.05, 200, 160};
  const auto open = rover_tracks::open_cells(c, r);
  ASSERT_EQ(open.size(), 200U * 160U);
  std::size_t n = 0;
  for (std::size_t j = 0; j < r.height; ++j) {
    for (std::size_t i = 0; i < r.width; ++i) {
      const Point p{r.origin_x + (static_cast<double>(i) + 0.5) * r.resolution,
        r.origin_y + (static_cast<double>(j) + 0.5) * r.resolution};
      const float away = open[j * r.width + i];
      ASSERT_EQ(away != rover_tracks::CLOSED, rover_tracks::holds(c, p)) << p.x << " " << p.y;
      if (away != rover_tracks::CLOSED) {
        ASSERT_NEAR(away, rover_tracks::nearest(c.line, p).distance, 1e-4) << p.x << " " << p.y;
        ++n;
      }
    }
  }
  // About its length by its width, and the round ends.
  EXPECT_NEAR(static_cast<double>(n) * 0.0025, 11.2 * 1.9 + M_PI * 0.97, 2.5);
}

TEST(Corridor, off_the_map_is_no_crash)
{
  const Corridor c{{{-50, -50}, {-40, -50}}, 1.0, 1.0};
  for (const float cell : rover_tracks::open_cells(c, {0.0, 0.0, 0.05, 40, 40})) {
    EXPECT_EQ(cell, rover_tracks::CLOSED);
  }
}
