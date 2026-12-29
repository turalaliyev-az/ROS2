#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "rover_orders/order_book.hpp"

using rover_orders::Limits;
using rover_orders::OrderBook;
using rover_orders::Purpose;
using rover_orders::Stage;

namespace
{

// The book with a clock, and a driver that answers its trips.
struct Desk
{
  explicit Desk(Limits l = {})
  : book(std::make_unique<OrderBook>(l, []() {return std::string("4821");},
      []() {return 1000.0;}))
  {
  }

  std::string order(const std::string & from = "A", const std::string & to = "B")
  {
    return book->submit("hall", from, to, "Əli", "", now);
  }

  void run(double seconds)
  {
    for (double t = 0.0; t < seconds; t += 0.2) {
      now += 0.2;
      book->tick(now);
    }
  }

  // The trip wanted now ends like this.
  void end(const std::string & result, const std::string & why = "")
  {
    ASSERT_TRUE(book->trip().has_value());
    book->trip_result(book->trip()->seq, result, why, now);
  }

  bool heading(Purpose p, const std::string & place)
  {
    return book->trip() && book->trip()->purpose == p && book->trip()->place == place;
  }

  Stage stage() {return book->open().front().stage;}

  // Order 1 up to the wait at its place `s`.
  void bring_to(Stage s)
  {
    order();
    run(0.4);
    end("arrived");
    if (s == Stage::Loading) {
      return;
    }
    EXPECT_EQ(book->loaded(1, now), "");
    run(6.0);
    end("arrived");
    if (s == Stage::Handover) {
      return;
    }
    EXPECT_EQ(book->enter_code(1, "4821", now), "");
  }

  std::unique_ptr<OrderBook> book;
  double now = 50.0;
};

}  // namespace

TEST(OrderBook, a_delivery_from_order_to_home)
{
  Desk d;
  EXPECT_EQ(d.order(), "");
  d.run(0.4);
  EXPECT_TRUE(d.heading(Purpose::Pickup, "A"));
  d.end("arrived");
  EXPECT_EQ(d.stage(), Stage::Loading);
  d.run(20.0);
  EXPECT_FALSE(d.book->trip()) << "it set off before the goods were on it";
  EXPECT_EQ(d.book->loaded(1, d.now), "");
  d.run(4.0);
  EXPECT_FALSE(d.book->trip()) << "it set off with hands still at the box";
  d.run(1.4);
  EXPECT_TRUE(d.heading(Purpose::Dropoff, "B"));
  d.end("arrived");
  EXPECT_EQ(d.stage(), Stage::Handover);
  EXPECT_NE(d.book->taken(1, d.now), "") << "handed over without the code";
  EXPECT_NE(d.book->enter_code(1, "0000", d.now), "");
  EXPECT_EQ(d.book->enter_code(1, "4821", d.now), "");
  d.run(30.0);
  EXPECT_FALSE(d.book->trip()) << "it drove off while the goods were being taken";
  EXPECT_EQ(d.book->taken(1, d.now), "");
  EXPECT_TRUE(d.book->open().empty());
  EXPECT_EQ(d.book->past().front().stage, Stage::Done);
  EXPECT_TRUE(d.book->past().front().code.empty());
  d.run(6.0);
  EXPECT_TRUE(d.heading(Purpose::Home, ""));
  d.end("arrived");
  d.run(60.0);
  EXPECT_FALSE(d.book->trip()) << "home once, not again and again";
}

TEST(OrderBook, orders_run_one_after_another_and_a_new_one_turns_it_round_on_the_way_home)
{
  Desk d;
  d.bring_to(Stage::Taking);
  EXPECT_EQ(d.order("C", "D"), "");
  d.run(1.0);
  EXPECT_FALSE(d.book->trip());
  d.book->taken(1, d.now);
  d.run(6.0);
  EXPECT_TRUE(d.heading(Purpose::Pickup, "C"));
  d.end("arrived");
  EXPECT_EQ(d.book->cancel(2, d.now), "");
  d.run(6.0);
  ASSERT_TRUE(d.heading(Purpose::Home, ""));
  const auto homeward = d.book->trip()->seq;
  d.order("E", "F");
  d.run(0.4);
  EXPECT_TRUE(d.heading(Purpose::Pickup, "E"));
  EXPECT_GT(d.book->trip()->seq, homeward);
  // What the driver still says about the old trip changes nothing.
  d.book->trip_result(homeward, "canceled", "", d.now);
  EXPECT_TRUE(d.heading(Purpose::Pickup, "E"));
  EXPECT_FALSE(d.book->paused());
}

TEST(OrderBook, nonsense_orders_are_refused)
{
  Desk d;
  EXPECT_NE(d.order("A", "A"), "");
  EXPECT_NE(d.order("", "B"), "");
  EXPECT_NE(d.order("A", std::string(1000, 'x')), "");
  EXPECT_TRUE(d.book->open().empty());
  Limits l;
  l.max_open = 2;
  Desk small(l);
  EXPECT_EQ(small.order(), "");
  EXPECT_EQ(small.order(), "");
  EXPECT_NE(small.order(), "");
}

TEST(OrderBook, nobody_comes_for_the_goods_they_go_back)
{
  Desk d;
  d.bring_to(Stage::Handover);
  d.run(599.0);
  EXPECT_EQ(d.stage(), Stage::Handover);
  d.run(8.0);
  EXPECT_EQ(d.stage(), Stage::Returning);
  EXPECT_TRUE(d.heading(Purpose::Return, "A"));
  EXPECT_NE(d.book->enter_code(1, "4821", d.now), "") << "the code works only at the recipient's";
  d.end("arrived");
  d.run(3600.0);
  EXPECT_EQ(d.stage(), Stage::Unloading) << "it must not leave with the goods on it";
  EXPECT_EQ(d.book->taken(1, d.now), "");
  EXPECT_EQ(d.book->past().front().stage, Stage::Failed);
  EXPECT_NE(d.book->past().front().message.find("gəlmədi"), std::string::npos);
}

TEST(OrderBook, nobody_loads_it_the_order_is_off)
{
  Desk d;
  d.bring_to(Stage::Loading);
  d.run(601.0);
  EXPECT_TRUE(d.book->open().empty());
  EXPECT_EQ(d.book->past().front().stage, Stage::Failed);
}

TEST(OrderBook, code_right_but_nobody_says_the_goods_are_off_a_person_must_look)
{
  Desk d;
  d.bring_to(Stage::Taking);
  d.order("C", "D");
  d.run(301.0);
  EXPECT_TRUE(d.book->paused());
  EXPECT_FALSE(d.book->trip());
  EXPECT_EQ(d.book->taken(1, d.now), "");
  EXPECT_EQ(d.book->past().front().stage, Stage::Done);
  d.run(20.0);
  EXPECT_FALSE(d.book->trip()) << "paused: the next order waits too";
  d.book->resume(d.now);
  d.run(0.4);
  EXPECT_TRUE(d.heading(Purpose::Pickup, "C"));
}

TEST(OrderBook, canceling_with_the_goods_on_board_brings_them_back)
{
  Desk d;
  d.bring_to(Stage::Loading);
  d.book->loaded(1, d.now);
  d.run(6.0);
  const auto out = d.book->trip()->seq;
  EXPECT_EQ(d.book->cancel(1, d.now), "");
  EXPECT_FALSE(d.book->trip()) << "the robot must stop, not go on to the recipient";
  d.run(6.0);
  EXPECT_TRUE(d.heading(Purpose::Return, "A"));
  EXPECT_NE(d.book->trip()->seq, out);
  EXPECT_NE(d.book->cancel(1, d.now), "") << "twice";
  d.end("arrived");
  d.book->taken(1, d.now);
  EXPECT_EQ(d.book->past().front().stage, Stage::Canceled);
}

TEST(OrderBook, no_way_there)
{
  Desk d;   // to the pickup: given up after three tries
  d.order();
  d.run(0.4);
  d.end("failed", "yol dardır");
  d.run(9.0);
  EXPECT_FALSE(d.book->trip());
  d.run(1.4);
  d.end("failed");
  d.run(10.4);
  d.end("failed", "yol dardır");
  EXPECT_TRUE(d.book->open().empty());
  EXPECT_NE(d.book->past().front().message.find("yol dardır"), std::string::npos);

  Desk e;   // to the recipient: the goods go back; no way back either: a person
  e.bring_to(Stage::Loading);
  e.book->loaded(1, e.now);
  e.run(6.0);
  e.end("impossible", "yer silinib");
  EXPECT_EQ(e.stage(), Stage::Returning);
  e.run(6.0);
  e.end("impossible");
  EXPECT_TRUE(e.book->paused());
  EXPECT_EQ(e.stage(), Stage::Returning) << "the goods are still on the robot";
  EXPECT_EQ(e.book->taken(1, e.now), "");
}

TEST(OrderBook, an_interrupted_trip_waits_for_a_person)
{
  for (const std::string how : {"stopped", "canceled", "whatever"}) {
    Desk d;
    d.order();
    d.run(0.4);
    d.end(how, "STOP basıldı");
    EXPECT_TRUE(d.book->paused());
    d.run(3600.0);
    EXPECT_FALSE(d.book->trip()) << "it set off again by itself after: " << how;
    EXPECT_EQ(d.stage(), Stage::ToPickup);
    d.book->resume(d.now);
    d.run(0.4);
    EXPECT_TRUE(d.heading(Purpose::Pickup, "A"));
  }
}

TEST(OrderBook, not_ready_yet_is_asked_again_for_a_minute)
{
  Desk d;
  d.order();
  d.run(0.4);
  d.end("refused", "mövqe yoxlanılır");
  EXPECT_FALSE(d.book->paused());
  d.run(5.2);
  ASSERT_TRUE(d.book->trip()) << "asked again";
  d.end("arrived");
  EXPECT_EQ(d.stage(), Stage::Loading);

  Desk e;
  e.order();
  for (int i = 0; i < 20 && !e.book->paused(); ++i) {
    e.run(5.4);
    e.end("refused", "lidar yoxdur");
  }
  EXPECT_TRUE(e.book->paused());
  EXPECT_NE(e.book->paused_why().find("lidar yoxdur"), std::string::npos);
  EXPECT_LT(e.now, 50.0 + 75.0);
}

TEST(OrderBook, guessing_the_code_is_locked)
{
  Desk d;
  d.bring_to(Stage::Handover);
  for (int i = 0; i < 5; ++i) {
    EXPECT_NE(d.book->enter_code(1, "1111", d.now), "");
  }
  EXPECT_NE(d.book->enter_code(1, "4821", d.now), "") << "locked: the right one does not work";
  EXPECT_EQ(d.stage(), Stage::Handover);
  d.run(61.0);
  EXPECT_EQ(d.book->enter_code(1, "4821", d.now), "");
}

TEST(OrderBook, a_pause_does_not_use_up_the_recipients_time)
{
  Desk d;
  d.bring_to(Stage::Handover);
  d.run(500.0);
  d.book->pause("operator dayandırdı");
  d.run(1000.0);
  EXPECT_EQ(d.stage(), Stage::Handover);
  d.book->resume(d.now);
  d.run(500.0);
  EXPECT_EQ(d.stage(), Stage::Handover);
}

TEST(OrderBook, after_a_restart_nothing_moves_until_a_person_says_so)
{
  for (const Stage at : {Stage::Loading, Stage::Handover}) {
    Desk d;
    d.bring_to(at);
    d.order("C", "D");
    Desk again;
    again.book->restore(d.book->dump());
    EXPECT_TRUE(again.book->paused());
    again.run(600.0);
    EXPECT_FALSE(again.book->trip());
    EXPECT_EQ(again.book->open().size(), 2U);
    again.book->resume(again.now);
    again.run(0.4);
    // Where it stands now nobody knows: it drives to the place again.
    EXPECT_TRUE(at == Stage::Loading ? again.heading(Purpose::Pickup, "A") :
      again.heading(Purpose::Dropoff, "B"));
    again.end("arrived");
    if (at == Stage::Handover) {
      EXPECT_EQ(again.book->enter_code(1, "4821", again.now), "") << "the code it was given";
    }
    EXPECT_EQ(again.order("E", "F"), "");
    EXPECT_EQ(again.book->open().back().id, 3U) << "a number is never given twice";
  }
}

TEST(OrderBook, a_damaged_record_is_thrown_out_whole)
{
  Desk d;
  d.bring_to(Stage::Loading);
  auto saved = d.book->dump();
  Desk again;
  saved["open"][0]["stage"] = "flying";
  EXPECT_THROW(again.book->restore(saved), std::exception);
  saved["open"][0].erase("stage");
  EXPECT_THROW(again.book->restore(saved), std::exception);
  EXPECT_THROW(again.book->restore(nlohmann::json::object()), std::exception);
  EXPECT_TRUE(again.book->open().empty());
  EXPECT_FALSE(again.book->paused());
}

TEST(OrderBook, codes_are_four_digits_and_differ)
{
  std::string first = rover_orders::random_code();
  bool differ = false;
  for (int i = 0; i < 20; ++i) {
    const std::string c = rover_orders::random_code();
    ASSERT_EQ(c.size(), 4U);
    EXPECT_EQ(c.find_first_not_of("0123456789"), std::string::npos);
    differ = differ || c != first;
  }
  EXPECT_TRUE(differ);
}
