// KeepOutLayer: a global costmap layer of places the robot does not fit.
//
// IsTraverseClear puts one where the robot's outline would hit something
// along the traverse (rover_traverse/footprint_fit.hpp), on the topic
// /traverse/keep_out (geometry_msgs/PointStamped, the costmap's frame). It is
// an obstacle disk here for keep_s, so the traverse drawn next goes another
// way; without it the planner, which sees only the circle inside the
// outline, drew the same one again. Clearing the whole costmap (the tree
// does it when no traverse can be drawn, and as a recovery) takes them all
// away: a place marked for something that has gone since (a person) must
// not close the only way for keep_s.
#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rover_traverse
{

class KeepOutLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("enabled", rclcpp::ParameterValue(true));
    // Absolute: relative, it was /global_costmap/traverse/keep_out, which
    // nothing publishes (the BT node is in the root namespace).
    declareParameter("topic", rclcpp::ParameterValue(std::string("/traverse/keep_out")));
    declareParameter("radius", rclcpp::ParameterValue(0.10));
    declareParameter("keep_s", rclcpp::ParameterValue(20.0));
    node->get_parameter(name_ + ".enabled", enabled_);
    node->get_parameter(name_ + ".radius", radius_);
    node->get_parameter(name_ + ".keep_s", keep_s_);
    std::string topic;
    node->get_parameter(name_ + ".topic", topic);
    clock_ = node->get_clock();
    sub_ = node->create_subscription<geometry_msgs::msg::PointStamped>(
      topic, 10, [this](geometry_msgs::msg::PointStamped::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        const double until = clock_->now().seconds() + keep_s_;
        for (auto & s : spots_) {
          if (std::hypot(s.x - m->point.x, s.y - m->point.y) < radius_) {
            s.until = until;      // the same place again
            return;
          }
        }
        spots_.push_back({m->point.x, m->point.y, until});
      });
    current_ = true;
  }

  void updateBounds(double, double, double, double * min_x, double * min_y, double * max_x,
                    double * max_y) override
  {
    if (!enabled_) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = clock_->now().seconds();
    // Expired spots are cleared once more: their bounds still count.
    for (const auto & s : spots_) {
      *min_x = std::min(*min_x, s.x - radius_ - 0.1);
      *min_y = std::min(*min_y, s.y - radius_ - 0.1);
      *max_x = std::max(*max_x, s.x + radius_ + 0.1);
      *max_y = std::max(*max_y, s.y + radius_ + 0.1);
    }
    spots_.erase(std::remove_if(spots_.begin(), spots_.end(),
                                [&](const Spot & s) {return s.until < now - 5.0;}),
                 spots_.end());
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i,
                   int max_j) override
  {
    if (!enabled_) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = clock_->now().seconds();
    const double res = master.getResolution();
    for (const auto & s : spots_) {
      if (s.until < now) {
        continue;
      }
      const int r = static_cast<int>(std::ceil(radius_ / res));
      int ci = 0;
      int cj = 0;
      master.worldToMapNoBounds(s.x, s.y, ci, cj);
      for (int j = std::max(cj - r, min_j); j <= std::min(cj + r, max_j - 1); ++j) {
        for (int i = std::max(ci - r, min_i); i <= std::min(ci + r, max_i - 1); ++i) {
          if (std::hypot(i - ci, j - cj) * res <= radius_) {
            master.setCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j),
                           nav2_costmap_2d::LETHAL_OBSTACLE);
          }
        }
      }
    }
  }

  // ClearEntireCostmap; not ClearCostmapAroundRobot (isClearable).
  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto & s : spots_) {
      s.until = std::min(s.until, clock_->now().seconds());   // cleared once more
    }
  }
  bool isClearable() override {return false;}

private:
  struct Spot
  {
    double x, y, until;
  };

  bool enabled_ = true;
  double radius_ = 0.10;
  double keep_s_ = 20.0;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_;
  std::mutex mutex_;
  std::vector<Spot> spots_;
};

}  // namespace rover_traverse

PLUGINLIB_EXPORT_CLASS(rover_traverse::KeepOutLayer, nav2_costmap_2d::Layer)
