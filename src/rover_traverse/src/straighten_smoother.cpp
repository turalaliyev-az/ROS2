// smoother_server plugin "rover_traverse::StraightenSmoother": the planned
// path pulled into straight legs (straighten.hpp), densified again to the
// costmap's resolution so IsTraverseClear and the controller see every cell,
// each pose facing along its leg, the last one as the goal asked.
//
// Parameters (<name>.): comfort_cost (int, 128), allow_unknown (bool, true).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/smoother.hpp"
#include "nav2_core/smoother_exceptions.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_traverse/straighten.hpp"
#include "tf2_ros/buffer.h"

namespace rover_traverse
{

class StraightenSmoother : public nav2_core::Smoother
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber>) override
  {
    auto node = parent.lock();
    if (!node) {
      throw nav2_core::SmootherException("rover_traverse: no node");
    }
    costmap_sub_ = costmap_sub;
    logger_ = node->get_logger();
    const auto comfort = declare(node, name + ".comfort_cost", rclcpp::ParameterValue(128));
    const auto unknown = declare(node, name + ".allow_unknown", rclcpp::ParameterValue(true));
    cfg_.comfort_cost = static_cast<unsigned char>(std::clamp<int64_t>(comfort.as_int(), 0, 252));
    cfg_.allow_unknown = unknown.as_bool();
    RCLCPP_INFO(logger_, "rover_traverse: straight legs, comfort cost %d, unknown %s",
                cfg_.comfort_cost, cfg_.allow_unknown ? "crossed" : "blocked");
  }

  void cleanup() override {costmap_sub_.reset();}
  void activate() override {}
  void deactivate() override {}

  bool smooth(nav_msgs::msg::Path & path, const rclcpp::Duration &) override
  {
    if (path.poses.size() < 3) {
      return true;
    }
    std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap;
    try {
      costmap = costmap_sub_->getCostmap();
    } catch (const std::exception & e) {
      throw nav2_core::FailedToSmoothPath(std::string("rover_traverse: no costmap: ") + e.what());
    }
    std::vector<Point> pts;
    pts.reserve(path.poses.size());
    for (const auto & p : path.poses) {
      pts.push_back({p.pose.position.x, p.pose.position.y});
    }
    std::vector<Point> dense;
    std::size_t legs = 0;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
      const auto idx = straighten(pts, *costmap, cfg_);
      std::vector<Point> corners;
      for (auto i : idx) {
        corners.push_back(pts[i]);
      }
      legs = corners.size() - 1;
      dense = densify(corners, costmap->getResolution());
    }
    const auto goal = path.poses.back();
    std::vector<geometry_msgs::msg::PoseStamped> poses;
    poses.reserve(dense.size());
    for (std::size_t k = 0; k < dense.size(); ++k) {
      geometry_msgs::msg::PoseStamped p;
      p.header = path.header;
      p.pose.position.x = dense[k].x;
      p.pose.position.y = dense[k].y;
      const Point & a = dense[k + 1 < dense.size() ? k : k - 1];
      const Point & b = dense[k + 1 < dense.size() ? k + 1 : k];
      const double yaw = std::atan2(b.y - a.y, b.x - a.x);
      p.pose.orientation.z = std::sin(yaw / 2.0);
      p.pose.orientation.w = std::cos(yaw / 2.0);
      poses.push_back(p);
    }
    poses.back().pose.orientation = goal.pose.orientation;
    RCLCPP_DEBUG(logger_, "rover_traverse: %zu poses -> %zu legs", path.poses.size(), legs);
    path.poses = std::move(poses);
    return true;
  }

private:
  static rclcpp::Parameter declare(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
    const rclcpp::ParameterValue & value)
  {
    if (!node->has_parameter(name)) {
      node->declare_parameter(name, value);
    }
    return node->get_parameter(name);
  }

  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  rclcpp::Logger logger_{rclcpp::get_logger("rover_traverse")};
  StraightenConfig cfg_;
};

}  // namespace rover_traverse

PLUGINLIB_EXPORT_CLASS(rover_traverse::StraightenSmoother, nav2_core::Smoother)
