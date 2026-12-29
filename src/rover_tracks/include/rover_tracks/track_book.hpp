// Ways taught by driving them ("teach and repeat"): the operator drives the
// robot along a way once, its places on the map are kept as a line, and the
// robot drives that line again by itself between virtual borders.
//
// Recording: a point every `spacing`. Backing up along the line takes its last
// points away again (an overshoot corrected); turning round and driving back
// is a new piece of it.
//
// Driving: to the line's start (an ordinary trip, no borders), then section by
// section (line.hpp: a line that comes back to itself is cut). For each the
// corridor is opened first, and the trip along it is asked for only once the
// planner's map shows the borders: without them no trip.
//
// No ROS here and no driving, as in rover_orders: trip() says where the robot
// should be going, whoever drives it (the web panel, with all its checks)
// answers with trip_result(). STOP, the joystick, another goal, a dead sensor
// or the robot outside its borders stop the way for good: only resume(),
// pressed by a person, goes on, from the place it got to.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"

#include "rover_tracks/line.hpp"

namespace rover_tracks
{

struct Limits
{
  double spacing = 0.20;        // m between recorded points
  double jump = 0.50;           // m between two looks 0.1 s apart: the robot's place was corrected
  std::size_t max_points = 20000;
  double min_length = 1.0;      // m: shorter is no way
  // A border nearer than this leaves the planner no room beside the line:
  // the circle it keeps free (~0.35 m) and what its legs keep off things.
  double side_min = 0.6;
  double side_max = 5.0;
  double side = 1.2;            // when none is given: room to pass a person in the middle
  double half_width = 0.32;     // m: the robot's, without padding
  double skip = 3.0;            // m of the line the planner may at most cut off
  double at_start = 0.3;        // m: this near the start it needs no trip there
  double open_timeout_s = 8.0;  // the borders must be on the planner's map by then
  double close_timeout_s = 4.0;  // taken for gone by then, answered or not
  double settle_s = 1.3;        // ... and in the copy its smoother reads (sent once a second)
  double retry_s = 10.0;        // after a way that was blocked
  int tries = 3;                // at one place
  double outside_slack = 0.15;  // m of the robot over a border: place errors, corners
  double outside_s = 1.5;
};

struct Track
{
  std::string map, name;
  Line points;
  double end_yaw = 0.0;         // how the robot stood at the end
  double left = 1.0, right = 1.0;
  double created = 0.0;         // unix seconds
};

struct Trip
{
  int64_t seq = 0;              // a new one is a new trip
  Pose goal;
  std::string text;
};

struct Event
{
  std::string level, text;
};

enum class Stage {Approach, Opening, Follow, Waiting, Stopped};
const char * stage_name(Stage s);

class TrackBook
{
public:
  TrackBook(Limits limits, int64_t first_seq);

  /// Where the robot is on the map now; nullopt: not known. `wall`: unix seconds.
  void on_pose(const std::optional<Pose> & pose, double now);
  /// The planner's map shows the corridor with this id.
  void on_shown(int64_t id, double now);
  void tick(double now);

  // Each returns why not ("" = done).
  std::string record(const std::string & map, double now);
  std::string finish();
  std::string save(const std::string & name, double left, double right, double wall);
  std::string discard();
  std::string remove(const std::string & map, const std::string & name);
  std::string set_sides(const std::string & map, const std::string & name, double left,
                        double right);
  std::string go(const std::string & map, const std::string & name, bool reverse, double now);
  std::string resume(double now);
  void stop(const std::string & why);
  void forget();                // a stopped way is not gone on with

  /// result: arrived | failed | impossible (no way there) | canceled | refused | stopped.
  void trip_result(int64_t seq, const std::string & result, const std::string & why, double now);

  const std::optional<Trip> & trip() const {return trip_;}
  /// The corridor open now, and its id (which changes with every change).
  const std::optional<Corridor> & corridor() const {return corridor_;}
  int64_t corridor_id() const {return corridor_id_;}

  nlohmann::json state() const;
  nlohmann::json dump() const;
  void restore(const nlohmann::json & data);   // throws on data it can't use
  bool take_changed();
  std::vector<Event> take_events();

private:
  struct Recording
  {
    std::string map;
    Line points;
    double end_yaw = 0.0;
    bool on = true;
    std::string ended;          // why it ended by itself
    std::size_t kept = 0;       // points when last written to the file
  };
  struct Run
  {
    std::string map, name;
    bool reverse = false;
    Line line;                  // the way it goes: turned round for `reverse`
    double left = 1.0, right = 1.0;
    std::optional<double> end_yaw;
    double length = 0.0;
    Stage stage = Stage::Approach;
    std::string why;
    std::vector<Line> parts;    // the sections still to go, from `from` on
    double from = 0.0;
    std::size_t part = 0;
    double part_from = 0.0;     // along the line where the current section begins
    double done = 0.0;          // m
    double off_max = 0.0, off_sum = 0.0;
    std::size_t off_n = 0;
    double since = 0.0;         // the stage began
    double shown = -1.0;        // the borders are on the planner's map since
    double retry_at = 0.0;
    int failed = 0;             // tries at one place
    double failed_at = -1.0;    // `done` then
    double outside_since = -1.0;
    bool approached = false;    // it is on the line (retries go on along it)
  };

  Track * find(const std::string & map, const std::string & name);
  std::string bad_sides(double left, double right) const;
  void begin(double from, double now);
  void open_part(double now);
  void set_off(double now);     // the trip for the current stage
  void close_corridor();
  void halt(const std::string & why);
  void event(const std::string & level, const std::string & text);
  std::string title() const;

  Limits limits_;
  int64_t seq_;
  std::vector<Track> tracks_;
  std::optional<Recording> recording_;
  std::optional<Run> run_;
  std::optional<Trip> trip_;
  std::optional<Corridor> corridor_;
  int64_t corridor_id_;
  // Taken down, but the planner may still have it: no other goal until it is gone.
  bool closing_ = false;
  double closing_since_ = -1.0, gone_ = -1.0;
  std::optional<Pose> pose_;
  double pose_at_ = -1e9;
  bool changed_ = false;
  std::vector<Event> events_;
};

}  // namespace rover_tracks
