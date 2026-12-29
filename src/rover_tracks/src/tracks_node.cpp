// tracks_node: ways taught by driving them (track_book.hpp) on ROS topics, for
// the web panel, which starts this program, drives the trips and shows the rest.
//
//   tracks/command (std_msgs/String, JSON)  {"cmd": "record", "map"} | {"cmd": "finish"} |
//       {"cmd": "save", "name", "left", "right"} | {"cmd": "discard"} |
//       {"cmd": "delete", "map", "name"} | {"cmd": "sides", "map", "name", "left", "right"} |
//       {"cmd": "go", "map", "name", "reverse"} | {"cmd": "resume"} |
//       {"cmd": "stop", "why"} | {"cmd": "forget"} | {"cmd": "trip", "seq", "result", "why"}
//   tracks/state (JSON, latched)  the ways, the recording, the drive, the trip wanted now
//   tracks/event (JSON)           {"level", "text"} for the operator
//
// and the points put down wherever the robot is left standing (point_book.hpp):
//
//   points/command  {"cmd": "map", "map"} | {"cmd": "start"} | {"cmd": "finish"} |
//       {"cmd": "here"} | {"cmd": "undo"} | {"cmd": "delete", "id"} |
//       {"cmd": "rename", "id", "name"} | {"cmd": "clear"} | {"cmd": "adopt", "map"}
//   points/state (JSON, latched)  the map they are on, whether they are collected, the points
//
//   /tracks/corridor, /tracks/corridor_shown  with the planner's CorridorLayer
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "rover_files/safe_json.hpp"
#include "rover_tracks/point_book.hpp"
#include "rover_tracks/track_book.hpp"

namespace rover_tracks
{

namespace
{

using json = nlohmann::json;

double steady()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double wall()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string text_of(const json & j)
{
  return j.dump(-1, ' ', false, json::error_handler_t::replace);
}

/// A file, and whether what it should hold has not been written yet.
struct Store
{
  std::string path;
  bool unsaved = false;
  double again = 0.0;
};

/// A frame's place, and since when it says nothing new.
struct Watch
{
  int64_t stamp = -1;
  double heard = -1e9;
};

constexpr double TOLD_S = 0.3;    // a drive command counts this long (they come at 20 Hz)

}  // namespace

class TracksNode : public rclcpp::Node
{
public:
  TracksNode()
  : Node("rover_tracks"),
    tracks_file_{declare_parameter<std::string>("store", "")},
    points_file_{declare_parameter<std::string>("points_store", "")},
    // Numbered from the start time: never a number of an earlier run.
    book_(limits(), static_cast<int64_t>(wall()) * 1000), tf_(get_clock()), listener_(tf_)
  {
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    state_pub_ = create_publisher<std_msgs::msg::String>("tracks/state", latched);
    event_pub_ = create_publisher<std_msgs::msg::String>("tracks/event", 20);
    corridor_pub_ = create_publisher<std_msgs::msg::String>("/tracks/corridor", latched);
    points_pub_ = create_publisher<std_msgs::msg::String>("points/state", latched);
    load(tracks_file_, "Yollar", "yazılmış yollar itdi, onları yenidən yazın",
      [this](const json & saved) {book_.restore(saved);});
    load(points_file_, "Nöqtələr", "yığılmış nöqtələr itdi, onları yenidən yığın",
      [this](const json & saved) {points_.restore(saved);});
    command_sub_ = create_subscription<std_msgs::msg::String>(
      "tracks/command", 20, [this](std_msgs::msg::String::SharedPtr m) {on_command(m->data);});
    shown_sub_ = create_subscription<std_msgs::msg::Int64>(
      "/tracks/corridor_shown", 10,
      [this](std_msgs::msg::Int64::SharedPtr m) {book_.on_shown(m->data, steady());});
    points_sub_ = create_subscription<std_msgs::msg::String>(
      "points/command", 20,
      [this](std_msgs::msg::String::SharedPtr m) {on_points_command(m->data);});
    // Whatever drives the robot, by hand or not, before and after the collision monitor.
    for (const char * topic : {"cmd_vel_smoothed", "cmd_vel"}) {
      drive_subs_.push_back(create_subscription<geometry_msgs::msg::Twist>(
          topic, 10, [this](geometry_msgs::msg::Twist::SharedPtr m) {
            if (std::abs(m->linear.x) > 1e-3 || std::abs(m->angular.z) > 1e-3) {
              told_at_ = steady();
            }
          }));
    }
    graph_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      "/slam_toolbox/graph_visualization", 1,
      [this](visualization_msgs::msg::MarkerArray::SharedPtr m) {on_graph(*m);});
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {tick();});
  }

private:
  Limits limits()
  {
    Limits l;
    l.half_width = declare_parameter<double>("half_width", l.half_width);
    l.spacing = declare_parameter<double>("spacing", l.spacing);
    l.retry_s = declare_parameter<double>("retry_s", l.retry_s);
    return l;
  }

  void load(const Store & file, const std::string & what, const std::string & lost,
            const std::function<void(const json &)> & restore)
  {
    using rover_files::Loaded;
    if (file.path.empty()) {
      RCLCPP_WARN(get_logger(), "%s: no file given, lost when this program ends", what.c_str());
      return;
    }
    json saved;
    Loaded how = rover_files::load_file(file.path, saved);
    if (how == Loaded::Ok || how == Loaded::FromCopy) {
      try {
        restore(saved);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "%s: %s", file.path.c_str(), e.what());
        how = Loaded::Lost;
      }
    }
    if (how == Loaded::FromCopy) {
      event("warn", what + " faylı zədələnmişdi, ehtiyat nüsxədən bərpa edildi");
    } else if (how == Loaded::Lost) {
      event("error", what + " faylı oxunmadı: " + lost);
    }
  }

  void save(Store & file, const std::string & what, const std::function<json()> & dump, double now)
  {
    // A full disk: the robot goes on, and it is tried again.
    if (!file.unsaved || now < file.again) {
      return;
    }
    try {
      rover_files::save_file(file.path, dump());
      file.unsaved = false;
    } catch (const std::exception & e) {
      file.again = now + 30.0;
      RCLCPP_ERROR(get_logger(), "%s", e.what());
      event("error", what + " yaddaşa yazılmır (disk doludur?)");
    }
  }

  void on_points_command(const std::string & data)
  {
    std::string why;
    try {
      const json c = json::parse(data);
      const std::string cmd = c.at("cmd").get<std::string>();
      if (cmd == "map") {
        points_.set_map(c.at("map").get<std::string>());
      } else if (cmd == "start") {
        why = points_.start();
      } else if (cmd == "finish") {
        why = points_.finish();
      } else if (cmd == "here") {
        why = points_.here();
      } else if (cmd == "undo") {
        why = points_.undo();
      } else if (cmd == "delete") {
        why = points_.remove(c.at("id").get<int64_t>());
      } else if (cmd == "rename") {
        why = points_.rename(c.at("id").get<int64_t>(), c.at("name").get<std::string>());
      } else if (cmd == "clear") {
        why = points_.clear();
      } else if (cmd == "adopt") {
        why = points_.adopt(c.at("map").get<std::string>());
      } else {
        RCLCPP_WARN(get_logger(), "unknown points command '%s'", cmd.c_str());
      }
    } catch (const json::exception & e) {
      RCLCPP_WARN(get_logger(), "bad points command: %s", e.what());
      return;
    }
    if (!why.empty()) {
      event("error", "Nöqtələr: " + why);
    }
    tick();
  }

  /// slam_toolbox's graph: a ball per node, where it is now.
  void on_graph(const visualization_msgs::msg::MarkerArray & all)
  {
    std::map<int, Point> nodes;
    for (const auto & m : all.markers) {
      if (m.type == m.SPHERE && m.action == m.ADD) {
        nodes[m.id] = {m.pose.position.x, m.pose.position.y};
      }
    }
    if (!nodes.empty()) {
      points_.on_graph(nodes);
    }
  }

  void on_command(const std::string & data)
  {
    std::string why;
    try {
      const json c = json::parse(data);
      const std::string cmd = c.at("cmd").get<std::string>();
      const double now = steady();
      const auto text = [&c](const char * key) {return c.at(key).get<std::string>();};
      if (cmd == "record") {
        why = book_.record(text("map"), now);
      } else if (cmd == "finish") {
        why = book_.finish();
      } else if (cmd == "save") {
        why = book_.save(
          text("name"), c.at("left").get<double>(), c.at("right").get<double>(), wall());
      } else if (cmd == "discard") {
        why = book_.discard();
      } else if (cmd == "delete") {
        why = book_.remove(text("map"), text("name"));
      } else if (cmd == "sides") {
        why = book_.set_sides(
          text("map"), text("name"), c.at("left").get<double>(), c.at("right").get<double>());
      } else if (cmd == "go") {
        why = book_.go(text("map"), text("name"), c.value("reverse", false), now);
      } else if (cmd == "resume") {
        why = book_.resume(now);
      } else if (cmd == "stop") {
        book_.stop(c.value("why", "operator dayandırdı"));
      } else if (cmd == "forget") {
        book_.forget();
      } else if (cmd == "trip") {
        book_.trip_result(
          c.at("seq").get<int64_t>(), text("result"), c.value("why", ""), now);
      } else {
        RCLCPP_WARN(get_logger(), "unknown command '%s'", cmd.c_str());
      }
    } catch (const json::exception & e) {
      RCLCPP_WARN(get_logger(), "bad command: %s", e.what());
      return;
    }
    if (!why.empty()) {
      event("error", "Yol: " + why);
    }
    tick();
  }

  /// The robot's place in `frame`; nullopt once nothing new has come for a second.
  std::optional<Pose> look(const std::string & frame, Watch & seen)
  {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_.lookupTransform(frame, "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
    // Its stamp going on is what tells a live one, whichever clock it is of.
    const rclcpp::Time stamp(t.header.stamp);
    if (stamp.nanoseconds() != seen.stamp) {
      seen.stamp = stamp.nanoseconds();
      seen.heard = steady();
    } else if (steady() - seen.heard > 1.0) {
      return std::nullopt;
    }
    return Pose{t.transform.translation.x, t.transform.translation.y,
      tf2::getYaw(t.transform.rotation)};
  }

  void tick()
  {
    const double now = steady();
    const auto on_map = look("map", map_seen_);
    book_.on_pose(on_map, now);
    book_.tick(now);
    points_.on_pose(on_map, look("odom", odom_seen_), now - told_at_ < TOLD_S, now);
    tracks_file_.unsaved |= book_.take_changed() && !tracks_file_.path.empty();
    points_file_.unsaved |= points_.take_changed() && !points_file_.path.empty();
    save(tracks_file_, "Yollar", [this]() {return book_.dump();}, now);
    save(points_file_, "Nöqtələr", [this]() {return points_.dump();}, now);
    for (const Event & e : book_.take_events()) {
      event(e.level, e.text);
    }
    for (const Event & e : points_.take_events()) {
      event(e.level, e.text);
    }
    if (book_.corridor_id() != corridor_sent_ || now - corridor_at_ > 1.0) {
      corridor_sent_ = book_.corridor_id();
      corridor_at_ = now;
      send_corridor();
    }
    publish(*state_pub_, text_of(book_.state()), tracks_said_, now);
    publish(*points_pub_, text_of(points_.state()), points_said_, now);
  }

  /// What was last said on a state topic, and when.
  struct Said
  {
    std::string text;
    double at = 0.0;
  };

  /// Several times a second while something moves: only what a person can see.
  static void publish(rclcpp::Publisher<std_msgs::msg::String> & pub, const std::string & text,
                      Said & said, double now)
  {
    if ((text != said.text && now - said.at > 0.15) || now - said.at > 1.0) {
      said = {text, now};
      std_msgs::msg::String m;
      m.data = text;
      pub.publish(m);
    }
  }

  void send_corridor()
  {
    json j = {{"id", book_.corridor_id()}, {"frame", "map"}};
    if (const auto & c = book_.corridor()) {
      j["left"] = c->left;
      j["right"] = c->right;
      j["line"] = json::array();
      for (const Point & p : c->line) {
        j["line"].push_back({p.x, p.y});
      }
    }
    std_msgs::msg::String m;
    m.data = text_of(j);
    corridor_pub_->publish(m);
  }

  void event(const std::string & level, const std::string & text)
  {
    std_msgs::msg::String m;
    m.data = text_of({{"level", level}, {"text", text}});
    event_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "%s: %s", level.c_str(), text.c_str());
  }

  Store tracks_file_, points_file_;
  TrackBook book_;
  PointBook points_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  Watch map_seen_, odom_seen_;
  double told_at_ = -1e9;
  int64_t corridor_sent_ = -1;
  double corridor_at_ = 0.0;
  Said tracks_said_, points_said_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_, event_pub_, corridor_pub_,
    points_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_, points_sub_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr> drive_subs_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr graph_sub_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr shown_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_tracks

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_tracks::TracksNode>());
  rclcpp::shutdown();
  return 0;
}
