#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <string>

#include "rover_tracks/point_book.hpp"

using rover_tracks::Point;
using rover_tracks::PointBook;
using rover_tracks::Pose;

class Points : public ::testing::Test
{
protected:
  void SetUp() override
  {
    book.set_map("zal");
    look();
  }
  void look(bool told = false)
  {
    now += 0.1;
    // Odometry in a frame of its own: the map's is turned and moved against it.
    book.on_pose(at, Pose{7.0 - at.y, at.x + 3.0, at.yaw + M_PI_2}, told, now);
  }
  void drive(double x, double y)
  {
    const double d = std::hypot(x - at.x, y - at.y);
    const Pose from = at;
    at.yaw = std::atan2(y - at.y, x - at.x);
    const int n = std::max(1, static_cast<int>(std::ceil(d / 0.03)));
    for (int k = 1; k <= n; ++k) {
      at.x = from.x + (x - from.x) * k / n;
      at.y = from.y + (y - from.y) * k / n;
      look(true);
    }
  }
  void stand(double seconds, bool told = false)
  {
    for (int k = 0; k < static_cast<int>(std::lround(seconds * 10)); ++k) {
      look(told);
    }
  }
  std::size_t count() {return book.spots().size();}
  bool said(const std::string & part)
  {
    bool found = false;
    for (const auto & e : book.take_events()) {
      found = found || e.text.find(part) != std::string::npos;
    }
    return found;
  }
  auto wait() {return book.state()["wait"];}

  PointBook book;
  Pose at;
  double now = 100.0;
};

TEST_F(Points, left_standing_for_3_s_puts_a_point_down)
{
  ASSERT_EQ(book.start(), "");
  drive(2, 0);
  stand(2.7);
  EXPECT_EQ(count(), 0u);
  EXPECT_EQ(wait(), 1);                    // the page counts down
  stand(0.6);
  ASSERT_EQ(count(), 1u);
  EXPECT_NEAR(book.spots()[0].at.x, 2.0, 1e-6);
  EXPECT_EQ(book.spots()[0].name, "Nöqtə 1");
  EXPECT_TRUE(said("Nöqtə 1 qoyuldu"));
  stand(60);                               // one stop, one point
  EXPECT_EQ(count(), 1u);
  EXPECT_TRUE(wait().is_null());
  drive(2, 3);
  stand(1.5);                              // only a short halt
  drive(4, 3);
  stand(3.5);
  ASSERT_EQ(count(), 2u);
  EXPECT_NEAR(book.spots()[1].at.y, 3.0, 1e-6);
  EXPECT_NEAR(book.spots()[1].at.yaw, 0.0, 1e-6);   // as it stood
}

TEST_F(Points, none_before_the_first_drive_and_none_after_the_end)
{
  drive(1, 0);
  stand(5);
  EXPECT_EQ(count(), 0u);                  // not asked for yet
  ASSERT_EQ(book.start(), "");
  stand(5);
  EXPECT_EQ(count(), 0u);
  drive(3, 0);
  stand(4);
  EXPECT_EQ(count(), 1u);
  ASSERT_EQ(book.finish(), "");
  EXPECT_TRUE(said("1 nöqtə qoyuldu"));
  drive(6, 0);
  stand(5);
  EXPECT_EQ(count(), 1u);
  EXPECT_NE(book.finish(), "");
}

TEST_F(Points, held_back_with_the_button_pressed_is_not_left_standing)
{
  book.start();
  drive(2, 0);
  stand(10, true);                         // an obstacle in front, still told to drive
  EXPECT_EQ(count(), 0u);
  stand(3.2);
  EXPECT_EQ(count(), 1u);
}

TEST_F(Points, moved_up_to_it_once_more_the_last_point_is_corrected)
{
  book.start();
  drive(2, 0);
  stand(4);
  drive(2.15, 0);
  stand(4);
  ASSERT_EQ(count(), 1u);
  EXPECT_NEAR(book.spots()[0].at.x, 2.15, 1e-6);
  EXPECT_TRUE(said("Nöqtə 1 düzəldildi"));
  // Back at an older one: it is there already, and stays as it is.
  drive(5, 0);
  stand(4);
  drive(2.25, 0);
  stand(4);
  EXPECT_EQ(count(), 2u);
  EXPECT_NEAR(book.spots()[0].at.x, 2.15, 1e-6);
  EXPECT_TRUE(said("Burada artıq nöqtə var: Nöqtə 1"));
}

TEST_F(Points, a_corrected_place_on_the_map_is_no_drive)
{
  book.start();
  drive(2, 0);
  stand(4);
  // The place on the map jumps, the wheels stand.
  const Pose wheels{7.0, 5.0, M_PI_2};
  for (int k = 0; k < 100; ++k) {
    now += 0.1;
    book.on_pose(Pose{2.6, 0.4, 0.1}, wheels, false, now);
  }
  EXPECT_EQ(count(), 1u);
}

TEST_F(Points, right_now_and_undone)
{
  EXPECT_NE(book.here(), "");
  book.start();
  ASSERT_EQ(book.here(), "");              // where it started
  EXPECT_EQ(count(), 1u);
  drive(3, 0);
  stand(4);
  EXPECT_EQ(count(), 2u);
  ASSERT_EQ(book.undo(), "");
  EXPECT_EQ(count(), 1u);
  stand(5);
  EXPECT_EQ(count(), 1u);                  // not put down again by itself
  drive(5, 0);
  stand(4);
  EXPECT_EQ(book.spots().back().id, 2);
}

TEST_F(Points, renamed_and_deleted)
{
  book.start();
  drive(2, 0);
  stand(4);
  drive(4, 0);
  stand(4);
  ASSERT_EQ(book.rename(1, "Anbar"), "");
  EXPECT_NE(book.rename(2, "Anbar"), "");
  EXPECT_NE(book.rename(2, ""), "");
  EXPECT_NE(book.rename(9, "x"), "");
  ASSERT_EQ(book.remove(1), "");
  EXPECT_NE(book.remove(1), "");
  drive(6, 0);
  stand(4);
  EXPECT_EQ(book.spots().back().id, 3);    // no number twice while others stand
  ASSERT_EQ(book.clear(), "");
  EXPECT_EQ(count(), 0u);
}

TEST_F(Points, no_place_no_point)
{
  book.on_pose(std::nullopt, Pose{}, false, now);
  EXPECT_NE(book.start(), "");
  look();
  ASSERT_EQ(book.start(), "");
  drive(2, 0);
  for (int k = 0; k < 50; ++k) {
    now += 0.1;
    book.on_pose(std::nullopt, Pose{7.0, 5.0, M_PI_2}, false, now);
  }
  EXPECT_EQ(count(), 0u);
  book.set_map("");
  EXPECT_NE(book.start(), "");
}

TEST_F(Points, every_map_has_its_own)
{
  book.start();
  drive(2, 0);
  stand(4);
  book.set_map("anbar");
  EXPECT_FALSE(book.collecting());         // the robot's place means something else now
  EXPECT_EQ(count(), 0u);
  book.set_map("zal");
  EXPECT_EQ(count(), 1u);
}

TEST_F(Points, points_of_a_map_being_drawn_live_on_only_in_the_map_saved_from_it)
{
  book.set_map("@1");
  look();
  book.start();
  drive(2, 0);
  stand(4);
  PointBook again;                         // the program restarted while SLAM ran on
  again.restore(book.dump());
  again.set_map("@1");
  EXPECT_EQ(again.spots().size(), 1u);
  again.set_map("@2");                     // another map is drawn
  EXPECT_EQ(again.dump()["maps"].size(), 0u);
  EXPECT_TRUE(book.state()["maps"].empty());
  ASSERT_EQ(book.adopt("yeni"), "");
  EXPECT_EQ(book.state()["maps"][0], "yeni");
  book.set_map("yeni");
  ASSERT_EQ(count(), 1u);
  EXPECT_EQ(book.dump()["maps"].size(), 1u);
  EXPECT_NE(book.adopt("@3"), "");
}

TEST_F(Points, they_move_with_the_map_slam_corrects)
{
  book.set_map("@1");
  look();
  book.start();
  drive(2, 0);
  stand(4);
  std::map<int, Point> nodes;
  for (int k = 0; k <= 20; ++k) {
    nodes[k] = {0.2 * k, 0.05 * (k % 3)};
  }
  book.on_graph(nodes);                    // tied
  book.on_graph(nodes);
  EXPECT_NEAR(book.spots()[0].at.x, 2.0, 1e-9);
  // A loop closed: everything turned by 0.1 rad round the origin and moved.
  const auto moved = [](const Point & p) {
      return Point{std::cos(0.1) * p.x - std::sin(0.1) * p.y + 0.3,
      std::sin(0.1) * p.x + std::cos(0.1) * p.y - 0.2};
    };
  std::map<int, Point> after;
  for (const auto & [id, p] : nodes) {
    after[id] = moved(p);
  }
  after[99] = {50, 50};                    // a node it was never tied to
  book.take_changed();
  book.on_graph(after);
  const Point want = moved({2.0, 0.0});
  EXPECT_NEAR(book.spots()[0].at.x, want.x, 1e-6);
  EXPECT_NEAR(book.spots()[0].at.y, want.y, 1e-6);
  EXPECT_NEAR(book.spots()[0].at.yaw, 0.1, 1e-6);
  EXPECT_TRUE(book.take_changed());
  book.on_graph(after);
  EXPECT_FALSE(book.take_changed());
  // On a finished map nothing moves them.
  book.adopt("yeni");
  book.set_map("yeni");
  book.on_graph(nodes);
  book.on_graph(after);
  EXPECT_NEAR(book.spots()[0].at.x, want.x, 1e-6);
}

TEST_F(Points, one_node_moves_them_without_turning)
{
  book.set_map("@1");
  look();
  book.start();
  drive(2, 0);
  stand(4);
  book.on_graph({{5, {1.9, 0.0}}});
  book.on_graph({{5, {2.4, 0.3}}});
  EXPECT_NEAR(book.spots()[0].at.x, 2.5, 1e-9);
  EXPECT_NEAR(book.spots()[0].at.y, 0.3, 1e-9);
  EXPECT_NEAR(book.spots()[0].at.yaw, 0.0, 1e-9);
}

TEST_F(Points, a_damaged_file_is_said_not_half_used)
{
  book.start();
  drive(2, 0);
  stand(4);
  EXPECT_THROW(book.restore({{"maps", {{"zal", {{{"id", 1}}}}}}}), std::exception);
  EXPECT_THROW(book.restore(nlohmann::json::object()), std::exception);
  EXPECT_EQ(count(), 1u);
}
