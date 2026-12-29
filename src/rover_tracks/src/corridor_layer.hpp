// CorridorLayer: the virtual borders of the way the robot is driving.
//
// tracks_node sends the open corridor once a second (/tracks/corridor,
// std_msgs/String, JSON: {"id", "frame", "line": [[x, y], ...], "left", "right"};
// no "line": none). Everything outside it is an obstacle in the global costmap,
// so no planned path leaves it, whatever is in the way. What it shows is
// answered on /tracks/corridor_shown (std_msgs/Int64, the id): the robot is
// sent along the line only then, and to any other place only once the borders
// are gone again.
//
// Inside it, places cost more the farther from the line they are: up to
// `near` no more than the straightener's comfort_cost (rover_traverse, 128), so
// the robot's legs stay that near the line and leave it only to go round
// something. Without it the shortest way between the borders was driven, half a
// metre off the line in corners with borders at 1 m (simulation, 2026-12-29).
//
// Unlike what the sensors marked, the borders stay through "clear the
// costmap" (the behaviour tree does it when it finds no path): the planner
// waits until they are back. A corridor nobody sends any more is dropped after
// `forget_s`: with tracks_node gone, ordinary goals must not be walled in. The
// panel stops the robot before that.
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"
#include "std_msgs/msg/string.hpp"

#include "rover_tracks/line.hpp"

namespace rover_tracks
{

class CorridorLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("enabled", rclcpp::ParameterValue(true));
    // Absolute: the costmap's node has a namespace of its own.
    declareParameter("topic", rclcpp::ParameterValue(std::string("/tracks/corridor")));
    declareParameter("forget_s", rclcpp::ParameterValue(10.0));
    declareParameter("near", rclcpp::ParameterValue(0.15));
    node->get_parameter(name_ + ".enabled", enabled_);
    node->get_parameter(name_ + ".forget_s", forget_s_);
    node->get_parameter(name_ + ".near", near_);
    std::string topic;
    node->get_parameter(name_ + ".topic", topic);
    shown_pub_ = rclcpp::create_publisher<std_msgs::msg::Int64>(node, topic + "_shown", 10);
    sub_ = node->create_subscription<std_msgs::msg::String>(
      topic, rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::SharedPtr m) {on_corridor(m->data);});
    current_ = true;
  }

  void updateBounds(double, double, double, double * min_x, double * min_y, double * max_x,
                    double * max_y) override
  {
    if (!enabled_) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (corridor_ && std::chrono::steady_clock::now() - heard_ >
      std::chrono::duration<double>(forget_s_))
    {
      RCLCPP_WARN(logger_, "The corridor is no longer sent: its borders are taken away");
      corridor_.reset();
      id_ = 0;
      repaint_ = true;
    }
    const nav2_costmap_2d::Costmap2D & grid = *layered_costmap_->getCostmap();
    const Raster now{grid.getOriginX(), grid.getOriginY(), grid.getResolution(),
      grid.getSizeInCellsX(), grid.getSizeInCellsY()};
    if (repaint_ || (corridor_ && !same(now, raster_))) {
      // Everywhere: new borders go up, the old ones come down.
      raster_ = now;
      open_ = corridor_ ? open_cells(*corridor_, raster_) : std::vector<float>{};
      *min_x = std::min(*min_x, grid.getOriginX());
      *min_y = std::min(*min_y, grid.getOriginY());
      *max_x = std::max(*max_x, grid.getOriginX() + grid.getSizeInMetersX());
      *max_y = std::max(*max_y, grid.getOriginY() + grid.getSizeInMetersY());
      painting_ = true;
      repaint_ = false;
    }
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i,
                   int max_j) override
  {
    if (!enabled_) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const auto w = static_cast<int>(master.getSizeInCellsX());
    const auto h = static_cast<int>(master.getSizeInCellsY());
    if (corridor_ && open_.size() == static_cast<std::size_t>(w) * static_cast<std::size_t>(h)) {
      for (int j = std::max(min_j, 0); j < std::min(max_j, h); ++j) {
        for (int i = std::max(min_i, 0); i < std::min(max_i, w); ++i) {
          const auto x = static_cast<unsigned int>(i), y = static_cast<unsigned int>(j);
          const float away = open_[static_cast<std::size_t>(j) * static_cast<std::size_t>(w) +
              static_cast<std::size_t>(i)];
          const unsigned char now = master.getCost(x, y);
          if (away == CLOSED) {
            master.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
          } else if (now != nav2_costmap_2d::NO_INFORMATION) {
            master.setCost(x, y, std::max(now, cost_at(away)));
          }
        }
      }
    }
    if (painting_) {
      painting_ = false;
      current_ = true;
      shown_ = id_;
    }
    // Every time: a lost answer must not hold the robot.
    if (id_ != 0 && shown_ == id_ && (!corridor_ || !open_.empty())) {
      std_msgs::msg::Int64 m;
      m.data = id_;
      shown_pub_->publish(m);
    }
  }

  // "Clear the costmap": the borders are painted again at the next update, and
  // until then this layer is not current, which the planner waits for.
  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (corridor_) {
      repaint_ = true;
      current_ = false;
    }
  }
  bool isClearable() override {return false;}

private:
  /// Nothing on the line, NEAR_COST at `near`, and on to FAR_COST a metre off:
  /// dear, but never an obstacle.
  unsigned char cost_at(double away) const
  {
    constexpr double NEAR_COST = 128.0, FAR_COST = 200.0;
    const double c = away <= near_ ? NEAR_COST * away / near_ :
      NEAR_COST + (FAR_COST - NEAR_COST) * std::min((away - near_) / 1.0, 1.0);
    return static_cast<unsigned char>(c);
  }

  static bool same(const Raster & a, const Raster & b)
  {
    return a.origin_x == b.origin_x && a.origin_y == b.origin_y &&
           a.resolution == b.resolution && a.width == b.width && a.height == b.height;
  }

  void on_corridor(const std::string & data)
  {
    try {
      const auto j = nlohmann::json::parse(data);
      const auto id = j.at("id").get<int64_t>();
      std::lock_guard<std::mutex> lock(mutex_);
      heard_ = std::chrono::steady_clock::now();
      if (id == id_) {
        return;
      }
      if (!corridor_ && !j.contains("line")) {
        id_ = id;
        if (!repaint_ && !painting_) {
          shown_ = id;       // nothing there, nothing to take away
        }
        return;
      }
      if (!j.contains("line")) {
        corridor_.reset();
      } else {
        const auto frame = j.at("frame").get<std::string>();
        if (frame != layered_costmap_->getGlobalFrameID()) {
          RCLCPP_ERROR(logger_, "A corridor in '%s', this costmap is in '%s': not shown",
                       frame.c_str(), layered_costmap_->getGlobalFrameID().c_str());
          return;
        }
        Corridor c{{}, j.at("left").get<double>(), j.at("right").get<double>()};
        for (const auto & p : j.at("line")) {
          c.line.push_back({p.at(0).get<double>(), p.at(1).get<double>()});
        }
        corridor_ = c;
      }
      id_ = id;
      repaint_ = true;
    } catch (const nlohmann::json::exception & e) {
      RCLCPP_ERROR(logger_, "A corridor that can't be read: %s", e.what());
    }
  }

  double forget_s_ = 10.0;
  double near_ = 0.15;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr shown_pub_;
  std::mutex mutex_;
  std::optional<Corridor> corridor_;
  int64_t id_ = 0;
  int64_t shown_ = 0;
  std::chrono::steady_clock::time_point heard_;
  Raster raster_;
  std::vector<float> open_;
  bool repaint_ = false;    // the whole costmap needs drawing at the next update
  bool painting_ = false;   // ... and this update does it
};

}  // namespace rover_tracks
