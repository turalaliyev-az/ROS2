// Points put down by driving: the operator drives the robot about, and wherever
// it is left standing for `still_s` a point is put down by itself, until the
// operator says that was all. Then the robot is sent to any of them.
//
// Both on a finished map and where there is none yet (SLAM draws the map as the
// robot goes): the points belong to whatever map set_map() named last. A map
// being drawn has a name beginning with '@'; its points go with it, unless
// adopt() gives them to the map saved from it.
//
// "Left standing" is judged by the wheels' odometry, which does not jump when
// the robot's place on the map is corrected, and nothing may be telling the
// robot to drive: held back by an obstacle, with the button still pressed, it
// has not been left there. No second point while it stands on.
//
// While SLAM draws a map it also corrects it: back at a place seen before, the
// whole map behind shifts, by decimetres on a long round. Each point is tied to
// the SLAM graph's nodes around it (on_graph) and moves with them.
//
// No ROS here and no driving, as in track_book.hpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"

#include "rover_tracks/line.hpp"
#include "rover_tracks/track_book.hpp"

namespace rover_tracks
{

struct PointLimits
{
  double still_s = 3.0;         // left standing this long: a point
  double still_m = 0.02;        // odometry's own wander meanwhile
  double still_rad = 0.035;
  double driven_m = 0.05;       // less than this from the last stop is the same stop
  double driven_rad = 0.17;
  double apart = 0.30;          // m: nearer to a point than this is that point again
  double tie_m = 1.5;           // graph nodes this near a point carry it
  std::size_t max_points = 500;
};

struct Spot
{
  int64_t id = 0;               // 1, 2, 3 ... on its map
  std::string name;
  Pose at;
};

class PointBook
{
public:
  explicit PointBook(PointLimits limits = PointLimits()) : limits_(limits) {}

  /// Whose points these are from now on ("": no map). Another map ends the
  /// collecting, and points of a map that was only being drawn are dropped.
  void set_map(const std::string & map);
  const std::string & map() const {return map_;}

  /// Several times a second: the robot's place on the map, the same by odometry
  /// alone (nullopt: not known), and whether something tells it to drive.
  void on_pose(const std::optional<Pose> & on_map, const std::optional<Pose> & by_wheels,
               bool told_to_drive, double now);
  /// Where the nodes of SLAM's graph are now, by their number.
  void on_graph(const std::map<int, Point> & nodes);

  // Each returns why not ("" = done).
  std::string start();
  std::string finish();
  std::string here();                          // a point right now, without the wait
  std::string undo();                          // the last one put down since start()
  std::string remove(int64_t id);
  std::string rename(int64_t id, const std::string & name);
  std::string clear();
  std::string adopt(const std::string & map);  // the points are also `map`'s from now on

  bool collecting() const {return on_;}
  const std::vector<Spot> & spots() const;

  nlohmann::json state() const;
  nlohmann::json dump() const;
  void restore(const nlohmann::json & data);   // throws on data it can't use
  bool take_changed();
  std::vector<Event> take_events();

private:
  /// A point as it was when it was tied to the graph, and the nodes it was tied to.
  struct Tie
  {
    Pose at;
    std::map<int, Point> nodes;
  };

  void put_down();
  void end();
  Spot * find(int64_t id);
  void event(const std::string & level, const std::string & text);

  PointLimits limits_;
  std::string map_;
  std::map<std::string, std::vector<Spot>> maps_;
  std::map<int64_t, Tie> ties_;                // the map being drawn's, by point
  bool on_ = false;
  std::vector<int64_t> placed_;                // since start(), in order
  std::optional<Pose> on_map_, by_wheels_;
  std::optional<Pose> rest_;                   // by odometry: where it stands, or stood last
  double rest_since_ = 0.0;
  std::optional<Pose> used_;                   // by odometry: the stop already dealt with
  double left_ = -1.0;                         // seconds until a point; < 0: none coming
  bool changed_ = false;
  std::vector<Event> events_;
};

}  // namespace rover_tracks
