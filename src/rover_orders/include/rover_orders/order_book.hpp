// Delivery orders: what the robot does for each, one order at a time.
//
//   queued -> to_pickup -> loading ("Yükləndi" pressed) -> to_dropoff
//     -> handover (the recipient's code) -> taking ("Götürdüm" pressed) -> done
//
// Nobody comes for the goods, or the way there is blocked: returning (back to
// the pickup) -> unloading (somebody takes them off) -> failed / canceled.
// With no order left the robot goes home, once.
//
// No ROS here and no driving: trip() says where the robot should be going, and
// whoever drives it (the web panel, with all its checks) answers with
// trip_result(). Anything that ended a trip other than arriving or finding no
// way (STOP, the joystick, another goal, a dead sensor) pauses the orders: the
// robot never sets off again by itself after that, nor after a restart.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"

namespace rover_orders
{

enum class Stage
{
  Queued, ToPickup, Loading, ToDropoff, Handover, Taking, Returning, Unloading,
  Done, Canceled, Failed
};

const char * stage_name(Stage s);
std::optional<Stage> stage_from(const std::string & name);

enum class Purpose {Pickup, Dropoff, Return, Home};
const char * purpose_name(Purpose p);

struct Order
{
  uint32_t id = 0;
  std::string map;         // the places are saved places of this map
  std::string from, to;
  std::string recipient, note;
  std::string code;        // four digits; gone once the order is over
  Stage stage = Stage::Queued;
  std::string message;     // why it is where it is (a return, a failure)
  Stage outcome = Stage::Done;   // what it ends as once the goods are off
  double created = 0.0, finished = 0.0;   // unix seconds
};

// Where the robot should be going now. A new `seq` is a new trip.
struct Trip
{
  int64_t seq = 0;
  Purpose purpose = Purpose::Home;
  uint32_t order = 0;      // 0: home, for no order
  std::string map, place;  // empty: home
};

struct Event
{
  std::string level, text;   // info | warn | error
};

struct Limits
{
  double loading_s = 600.0;     // nobody loads it: the order is off
  double handover_s = 600.0;    // nobody comes for it: back to the pickup
  double taking_s = 300.0;      // code right, goods not reported taken: ask a person
  double depart_s = 5.0;        // after a button press: hands away from the robot
  double retry_s = 10.0;        // between tries at a place it found no way to
  int tries = 3;
  double refused_wait_s = 5.0;  // the panel can't start the trip yet: ask again
  double refused_s = 60.0;      // ... and give up asking
  int wrong_codes = 5;          // then the code is locked for lock_s
  double lock_s = 60.0;
  std::size_t max_open = 50;
  std::size_t max_past = 50;
  bool go_home = true;
};

class OrderBook
{
public:
  // code: gives a new hand-over code; wall: unix seconds; first_seq: trips are
  // numbered from here (another run of the program must not repeat numbers).
  OrderBook(
    Limits limits, std::function<std::string()> code, std::function<double()> wall,
    int64_t first_seq = 1);

  // Requests. Each gives "" or why not. `now`: steady seconds.
  std::string submit(
    const std::string & map, const std::string & from, const std::string & to,
    const std::string & recipient, const std::string & note, double now);
  std::string cancel(uint32_t id, double now);
  std::string loaded(uint32_t id, double now);
  std::string enter_code(uint32_t id, const std::string & code, double now);
  // The goods are off the robot: taken by the recipient, or back at the pickup;
  // while paused also wherever the robot happens to stand.
  std::string taken(uint32_t id, double now);
  void pause(const std::string & why);
  void resume(double now);

  // How trip `seq` ended: arrived | failed (no way there) | impossible (no such
  // place) | refused (not started: ask again) | anything else: interrupted.
  void trip_result(int64_t seq, const std::string & result, const std::string & why, double now);
  void tick(double now);

  const std::optional<Trip> & trip() const {return trip_;}
  bool paused() const {return paused_;}
  const std::string & paused_why() const {return paused_why_;}
  const std::deque<Order> & open() const {return open_;}      // the first may be under way
  const std::deque<Order> & past() const {return past_;}      // newest first
  const Order * running() const;
  // Seconds left of the wait at a place, -1: not waiting (or no limit).
  double wait_left(double now) const;
  double locked_for(double now) const;

  std::vector<Event> take_events();
  bool take_changed();                                        // to be saved

  nlohmann::json state(double now) const;                     // for the panel
  nlohmann::json dump() const;                                // for the file
  void restore(const nlohmann::json & saved);                 // throws on nonsense

private:
  Order * find_running(uint32_t id);
  void set_stage(Order & o, Stage s, double now);
  void start_trip(Purpose p, const Order * o);
  void finish(Stage as, std::string message, double now);
  void send_back(const std::string & why, Stage outcome, double now);
  void no_way(const std::string & why, double now);
  void say(const std::string & level, const std::string & text);

  Limits lim_;
  std::function<std::string()> new_code_;
  std::function<double()> wall_;
  std::deque<Order> open_, past_;
  std::optional<Trip> trip_;
  int64_t next_seq_;
  uint32_t next_id_ = 1;
  bool paused_ = false;
  std::string paused_why_;
  double hold_until_ = -1e18;     // no trip starts before this
  double waiting_since_ = 0.0;    // steady: the robot stands waiting for a person
  double refused_since_ = -1.0;
  int failed_tries_ = 0;
  int wrong_codes_ = 0;
  double locked_until_ = -1e18;
  bool home_due_ = false;
  bool changed_ = false;
  std::vector<Event> events_;
};

std::string random_code();        // four digits from the system's random source

}  // namespace rover_orders
