// Bay detector: finds the warehouse's I/O bay in the lidar scan and tells
// Nav2's docking server where it is, relative to the rover (bay_fit.cpp).
//
//   in    /scan, TF (laser -> base_footprint, map -> base_footprint)
//   out   /warehouse/detected_dock_pose   PoseStamped in base_footprint: the docked pose,
//                                         for the bay docking server (opennav_docking)
//         /warehouse/bay/status           String JSON, 2 Hz: what it sees, or why not
//
// Runs only while the bay is within reach (the map, through AMCL, says where
// to look); the measurement itself is the lidar's alone.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_warehouse/bay_fit.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rover_warehouse
{

namespace
{
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class BayDetector : public rclcpp::Node
{
public:
  BayDetector()
  : Node("bay_detector")
  {
    const double io_x = declare_parameter("floor.io_x", -0.60);
    const double dock_y = declare_parameter("floor.dock_y", -1.05);
    const double half = declare_parameter("bay.half_width", 0.45);
    const double wall = declare_parameter("bay.wall", 0.05);
    const double from_y = declare_parameter("bay.from_y", -1.45);
    const double fence_y = declare_parameter("bay.fence_y", -0.62);
    range_ = declare_parameter("detect_range", 2.5);
    bay_ = Pose2{io_x, dock_y, M_PI / 2.0};   // docked facing the aisle (+y)
    geometry_.guide_y = half - wall / 2.0;
    geometry_.guide_from = from_y - dock_y;
    geometry_.guide_to = fence_y - dock_y;

    tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/warehouse/detected_dock_pose", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/warehouse/bay/status", 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("/scan",
        rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::SharedPtr m) {on_scan(*m);});
  }

private:
  bool lookup(const std::string & target, const std::string & source, Pose2 & out)
  {
    try {
      const auto t = tf_->lookupTransform(target, source, tf2::TimePointZero);
      out = Pose2{t.transform.translation.x, t.transform.translation.y,
        yaw_of(t.transform.rotation)};
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    Pose2 laser, robot;
    if (!lookup("base_footprint", scan.header.frame_id, laser) ||
      !lookup("map", "base_footprint", robot))
    {
      return;
    }
    // Where the map says the bay is, as the rover sees it.
    const Pose2 expected = compose(inverse(robot), bay_);
    if (std::hypot(expected.x, expected.y) > range_) {
      return;
    }
    std::vector<Point2> pts;
    pts.reserve(scan.ranges.size());
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
        continue;
      }
      const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const Pose2 p = compose(laser, Pose2{r * std::cos(a), r * std::sin(a), 0.0});
      pts.push_back(Point2{p.x, p.y});
    }
    const BayFit fit = fit_bay(pts, expected, geometry_);
    if (fit.ok) {
      geometry_msgs::msg::PoseStamped m;
      m.header.stamp = scan.header.stamp;
      m.header.frame_id = "base_footprint";
      m.pose.position.x = fit.dock.x;
      m.pose.position.y = fit.dock.y;
      m.pose.orientation.z = std::sin(fit.dock.yaw / 2.0);
      m.pose.orientation.w = std::cos(fit.dock.yaw / 2.0);
      pose_pub_->publish(m);
    }
    const auto now = std::chrono::steady_clock::now();
    if (now - last_status_ > std::chrono::milliseconds(500)) {
      last_status_ = now;
      // The fitted bay against the map's, in the map: how far off AMCL is.
      const Pose2 seen = compose(robot, fit.dock);
      char text[320];
      std::snprintf(text, sizeof(text),
        "{\"ok\":%s,\"why\":\"%s\",\"left\":%d,\"right\":%d,\"front\":%d,\"rms\":%.4f,"
        "\"x\":%.3f,\"y\":%.3f,\"yaw\":%.4f,\"map_dx\":%.3f,\"map_dy\":%.3f}",
        fit.ok ? "true" : "false", fit.why.c_str(), fit.left, fit.right, fit.front, fit.rms,
        fit.dock.x, fit.dock.y, fit.dock.yaw, fit.ok ? seen.x - bay_.x : 0.0,
        fit.ok ? seen.y - bay_.y : 0.0);
      std_msgs::msg::String s;
      s.data = text;
      status_pub_->publish(s);
    }
  }

  Pose2 bay_;
  BayGeometry geometry_;
  double range_ = 2.5;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::chrono::steady_clock::time_point last_status_{};
};

}  // namespace rover_warehouse

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_warehouse::BayDetector>());
  rclcpp::shutdown();
  return 0;
}
