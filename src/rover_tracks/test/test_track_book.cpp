#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "rover_tracks/track_book.hpp"

using rover_tracks::Limits;
using rover_tracks::Pose;
using rover_tracks::Stage;
using rover_tracks::TrackBook;

class Tracks : public ::testing::Test
{
protected:
  /// Drive (or be driven) straight to (x, y), seen every 0.1 s at 0.3 m/s.
  void drive(double x, double y, bool backward = false)
  {
    const double d = std::hypot(x - at.x, y - at.y);
    const double way = std::atan2(y - at.y, x - at.x);
    at.yaw = backward ? way + M_PI : way;
    const int n = std::max(1, static_cast<int>(std::ceil(d / 0.03)));
    const Pose from = at;
    for (int k = 1; k <= n; ++k) {
      at.x = from.x + (x - from.x) * k / n;
      at.y = from.y + (y - from.y) * k / n;
      look();
    }
  }
  void look()
  {
    now += 0.1;
    book.on_pose(at, now);
    book.tick(now);
  }
  void wait(double seconds)
  {
    for (int k = 0; k < static_cast<int>(seconds * 10); ++k) {
      look();
    }
  }
  /// Teach a way through `corners`, from the first one.
  void teach(const std::string & name, const std::vector<std::pair<double, double>> & corners)
  {
    at = {corners[0].first, corners[0].second, 0.0};
    look();
    ASSERT_EQ(book.record("zal", now), "");
    for (std::size_t k = 1; k < corners.size(); ++k) {
      drive(corners[k].first, corners[k].second);
    }
    ASSERT_EQ(book.finish(), "");
    ASSERT_EQ(book.save(name, 1.0, 0.8, 5.0), "");
  }
  std::string stage() {return book.state()["run"].is_null() ? "" : book.state()["run"]["stage"];}
  void arrive() {book.trip_result(book.trip()->seq, "arrived", "", now);}
  bool said(const std::string & part)
  {
    bool found = false;
    for (const auto & e : book.take_events()) {
      found = found || e.text.find(part) != std::string::npos;
    }
    return found;
  }
  /// The planner's map shows the borders; the trip along the line is then asked for.
  void show()
  {
    book.on_shown(book.corridor_id(), now);
    wait(1.5);
  }

  TrackBook book{Limits{}, 1000};
  Pose at;
  double now = 100.0;
};

TEST_F(Tracks, a_point_every_20_cm_is_recorded_while_it_is_driven)
{
  teach("A", {{0, 0}, {10, 0}, {10, 5}});
  const auto t = book.state()["tracks"][0];
  EXPECT_NEAR(t["points"].get<int>(), 72, 4);
  EXPECT_NEAR(t["length"].get<double>(), 15.0, 0.2);
  const auto end = t["line"].back();
  EXPECT_NEAR(end[1].get<double>(), 5.0, 0.051);     // where the robot stood at the end
  EXPECT_LE(t["line"].size(), 6U);       // drawn with its corners only
  EXPECT_TRUE(said("Yol yadda saxlanıldı: A"));
}

TEST_F(Tracks, standing_and_turning_round_adds_nothing)
{
  look();
  ASSERT_EQ(book.record("zal", now), "");
  for (int k = 0; k < 60; ++k) {
    at.yaw = 0.1 * k;
    look();
  }
  EXPECT_EQ(book.state()["recording"]["points"], 1);
}

TEST_F(Tracks, backing_up_takes_the_overshoot_away)
{
  look();
  ASSERT_EQ(book.record("zal", now), "");
  drive(5, 0);
  drive(3, 0, true);
  drive(3, 4);
  book.finish();
  EXPECT_NEAR(book.state()["recording"]["length"].get<double>(), 7.0, 0.5);
}

TEST_F(Tracks, turning_round_and_driving_back_is_part_of_the_way)
{
  look();
  ASSERT_EQ(book.record("zal", now), "");
  drive(5, 0);
  drive(0, 0);
  book.finish();
  EXPECT_NEAR(book.state()["recording"]["length"].get<double>(), 10.0, 0.5);
}

TEST_F(Tracks, a_place_that_jumps_ends_the_recording_but_keeps_it)
{
  look();
  ASSERT_EQ(book.record("zal", now), "");
  drive(4, 0);
  at.y = 3.0;
  look();
  EXPECT_FALSE(book.state()["recording"]["on"].get<bool>());
  EXPECT_TRUE(said("sıçradı"));
  EXPECT_EQ(book.save("A", 1.0, 1.0, 0.0), "");
}

TEST_F(Tracks, what_is_refused)
{
  EXPECT_NE(book.record("zal", now), "");      // its place is not known yet
  look();
  EXPECT_EQ(book.record("zal", now), "");
  EXPECT_NE(book.record("zal", now), "");
  drive(0.5, 0);
  EXPECT_NE(book.save("A", 1.0, 1.0, 0.0), "");      // half a metre
  drive(5, 0);
  EXPECT_NE(book.save("", 1.0, 1.0, 0.0), "");
  EXPECT_NE(book.save("A", 0.3, 1.0, 0.0), "");      // no room for the robot
  EXPECT_NE(book.save("A", 1.0, NAN, 0.0), "");
  EXPECT_EQ(book.save("A", 1.0, 1.0, 0.0), "");
  EXPECT_NE(book.go("zal", "B", false, now), "");
  EXPECT_NE(book.go("başqa", "A", false, now), "");
  EXPECT_NE(book.resume(now), "");
  now += 5.0;
  EXPECT_NE(book.go("zal", "A", false, now), "");    // nothing heard of its place for 5 s
}

TEST_F(Tracks, first_to_its_start_then_along_it_between_the_borders)
{
  teach("A", {{0, 0}, {10, 0}});
  drive(4, 3);
  ASSERT_EQ(book.go("zal", "A", false, now), "");
  EXPECT_EQ(stage(), "approach");
  EXPECT_FALSE(book.corridor());           // the way there is an ordinary trip
  EXPECT_NEAR(book.trip()->goal.x, 0.0, 1e-9);
  EXPECT_NEAR(book.trip()->goal.yaw, 0.0, 0.01);
  const auto first = book.trip()->seq;
  drive(0.1, 0.1);
  arrive();
  EXPECT_EQ(stage(), "opening");
  EXPECT_FALSE(book.trip());               // not before the planner has the borders
  ASSERT_TRUE(book.corridor());
  EXPECT_DOUBLE_EQ(book.corridor()->left, 1.0);
  EXPECT_DOUBLE_EQ(book.corridor()->right, 0.8);
  book.on_shown(book.corridor_id() - 1, now);     // an earlier corridor's answer
  wait(3.0);
  EXPECT_FALSE(book.trip());
  show();
  EXPECT_EQ(stage(), "follow");
  ASSERT_TRUE(book.trip());
  EXPECT_NE(book.trip()->seq, first);
  EXPECT_NEAR(book.trip()->goal.x, 10.0, 0.2);
  drive(5, 0.2);
  EXPECT_NEAR(book.state()["run"]["done"].get<double>(), 5.0, 0.05);
  drive(9.95, 0);
  const auto id = book.corridor_id();
  arrive();
  EXPECT_EQ(stage(), "");
  EXPECT_FALSE(book.corridor());
  EXPECT_NE(book.corridor_id(), id);
  EXPECT_TRUE(said("keçildi"));
}

TEST_F(Tracks, backwards_the_sides_change_places)
{
  teach("A", {{0, 0}, {10, 0}});
  ASSERT_EQ(book.go("zal", "A", true, now), "");    // it stands at the far end
  EXPECT_EQ(stage(), "opening");
  EXPECT_DOUBLE_EQ(book.corridor()->left, 0.8);
  EXPECT_DOUBLE_EQ(book.corridor()->right, 1.0);
  show();
  EXPECT_NEAR(book.trip()->goal.x, 0.0, 1e-9);
  EXPECT_NEAR(std::abs(book.trip()->goal.yaw), M_PI, 0.01);
}

TEST_F(Tracks, borders_that_never_show_mean_no_drive)
{
  teach("A", {{0, 0}, {10, 0}});
  book.go("zal", "A", true, now);
  wait(9.0);
  EXPECT_EQ(stage(), "stopped");
  EXPECT_FALSE(book.corridor());
  EXPECT_FALSE(book.trip());
  EXPECT_TRUE(said("virtual sərhədlər"));
}

TEST_F(Tracks, out_and_back_is_driven_in_two_parts)
{
  teach("A", {{0, 0}, {10, 0}, {0, 0}});
  book.go("zal", "A", false, now);
  show();
  EXPECT_NEAR(book.trip()->goal.x, 10.0, 0.3);
  drive(9.9, 0);
  arrive();
  EXPECT_EQ(stage(), "opening");
  show();
  EXPECT_NEAR(book.trip()->goal.x, 0.0, 0.3);
  drive(5, 0);
  EXPECT_NEAR(book.state()["run"]["done"].get<double>(), 15.0, 0.5);   // the tip: whole steps
}

TEST_F(Tracks, stopped_it_waits_for_a_person_and_goes_on_from_there)
{
  teach("A", {{0, 0}, {10, 0}});
  drive(0, 0);
  book.go("zal", "A", false, now);
  show();
  drive(6, 0);
  book.trip_result(book.trip()->seq, "canceled", "STOP basıldı", now);
  EXPECT_EQ(stage(), "stopped");
  EXPECT_FALSE(book.corridor());           // the robot may be sent elsewhere
  wait(60.0);
  EXPECT_FALSE(book.trip());
  ASSERT_EQ(book.resume(now), "");
  EXPECT_EQ(stage(), "opening");           // it still stands on the line
  EXPECT_NEAR(book.corridor()->line.front().x, 6.0, 0.05);
  // Taken elsewhere meanwhile: back to where it stopped first.
  book.stop("yenə");
  drive(6, 4);
  ASSERT_EQ(book.resume(now), "");
  EXPECT_EQ(stage(), "approach");
  EXPECT_NEAR(book.trip()->goal.x, 6.0, 0.05);
  EXPECT_NEAR(book.trip()->goal.y, 0.0, 0.05);
}

TEST_F(Tracks, the_borders_count_until_the_planner_has_lost_them)
{
  const auto borders = [&]() {return book.state()["borders"].get<std::string>();};
  teach("A", {{0, 0}, {10, 0}});
  drive(0, 0);
  EXPECT_EQ(borders(), "");
  book.go("zal", "A", false, now);
  EXPECT_EQ(borders(), "up");
  show();
  book.stop("başqa hədəf");
  EXPECT_EQ(borders(), "going");
  wait(1.0);
  book.on_shown(book.corridor_id() - 1, now);      // the borders themselves, still there
  wait(1.0);
  EXPECT_EQ(borders(), "going");
  book.on_shown(book.corridor_id(), now);
  wait(1.0);
  EXPECT_EQ(borders(), "going");                   // the smoother's copy is a second behind
  wait(0.5);
  EXPECT_EQ(borders(), "");
  // No answer (navigation is down): not for ever.
  ASSERT_EQ(book.resume(now), "");
  EXPECT_EQ(borders(), "up");
  book.stop("yenə");
  wait(3.0);
  EXPECT_EQ(borders(), "going");
  wait(1.5);
  EXPECT_EQ(borders(), "");
}

TEST_F(Tracks, a_blocked_way_is_tried_again_and_then_left)
{
  teach("A", {{0, 0}, {10, 0}});
  book.go("zal", "A", true, now);
  show();
  for (int k = 0; k < 2; ++k) {
    const auto seq = book.trip()->seq;
    book.trip_result(seq, "failed", "", now);
    EXPECT_EQ(stage(), "waiting");
    EXPECT_TRUE(book.corridor());          // the borders stay up
    EXPECT_FALSE(book.trip());
    wait(10.5);
    ASSERT_TRUE(book.trip());
    EXPECT_NE(book.trip()->seq, seq);
  }
  book.trip_result(book.trip()->seq, "failed", "dardır", now);
  EXPECT_EQ(stage(), "stopped");
  EXPECT_EQ(book.state()["run"]["why"], "yol bağlıdır (dardır)");
}

TEST_F(Tracks, over_a_border_it_is_stopped)
{
  teach("A", {{0, 0}, {10, 0}});
  drive(0, 0);
  book.go("zal", "A", false, now);
  show();
  drive(5, 0.5);                           // its left side at 0.82 m: inside
  wait(3.0);
  EXPECT_EQ(stage(), "follow");
  drive(5.2, 0.95);                        // 27 cm over the left border
  wait(1.0);
  EXPECT_EQ(stage(), "follow");            // a moment is no reason
  wait(1.0);
  EXPECT_EQ(stage(), "stopped");
  EXPECT_FALSE(book.trip());
  EXPECT_TRUE(said("kənara çıxdı"));
}

TEST_F(Tracks, an_old_trips_answer_changes_nothing)
{
  teach("A", {{0, 0}, {10, 0}});
  book.go("zal", "A", true, now);
  show();
  book.trip_result(book.trip()->seq - 1, "arrived", "", now);
  EXPECT_EQ(stage(), "follow");
}

TEST_F(Tracks, kept_over_a_restart_but_never_driven_on)
{
  teach("A", {{0, 0}, {10, 0}});
  look();
  ASSERT_EQ(book.record("zal", now), "");
  drive(10, 6);
  EXPECT_TRUE(book.take_changed());        // written while it is recorded, too
  TrackBook again{Limits{}, 9000};
  again.restore(book.dump());
  const auto s = again.state();
  EXPECT_EQ(s["tracks"][0]["name"], "A");
  EXPECT_DOUBLE_EQ(s["tracks"][0]["right"].get<double>(), 0.8);
  EXPECT_FALSE(s["recording"]["on"].get<bool>());
  EXPECT_NEAR(s["recording"]["length"].get<double>(), 6.0, 0.3);
  EXPECT_TRUE(s["run"].is_null());
  EXPECT_FALSE(again.trip());
}

TEST_F(Tracks, a_damaged_file_is_said_not_half_used)
{
  EXPECT_ANY_THROW(book.restore({{"tracks", {{{"map", "zal"}}}}}));
  EXPECT_ANY_THROW(book.restore({{"something", 1}}));
  EXPECT_TRUE(book.state()["tracks"].empty());
}

TEST_F(Tracks, deleted_and_changed_only_while_it_is_not_driven)
{
  teach("A", {{0, 0}, {10, 0}});
  book.go("zal", "A", true, now);
  EXPECT_NE(book.remove("zal", "A"), "");
  EXPECT_NE(book.set_sides("zal", "A", 2.0, 2.0), "");
  book.stop("");
  EXPECT_EQ(book.set_sides("zal", "A", 2.0, 0.7), "");
  ASSERT_EQ(book.resume(now), "");
  EXPECT_DOUBLE_EQ(book.corridor()->left, 0.7);      // on the way back
  book.stop("");
  EXPECT_EQ(book.remove("zal", "A"), "");
  EXPECT_NE(book.resume(now), "");
  EXPECT_TRUE(book.state()["tracks"].empty());
}
