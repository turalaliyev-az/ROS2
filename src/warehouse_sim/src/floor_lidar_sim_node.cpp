// Simulated 2-D lidar on the warehouse floor: stands in for the rover's LD19
// next to nav2_loopback_sim (which moves the robot). Its rays are cast against
// the floor's exact geometry (floor_map's solids), not a raster, so the I/O
// bay's 5 cm clearances come out as they are in the real one.
//
//   in    TF odom -> base_footprint     the simulator's odometry (exact: no slip there)
//         TF base_footprint -> laser_frame
//         /sim_initialpose              where the simulator put the robot: its true map -> odom
//   out   /scan                         LaserScan, 10 Hz, ~0.8 deg, +-1 cm noise
//         /sim/ground_truth             PoseStamped (map): where the robot really is, for tests
//
// The true pose is the simulator's, never AMCL's: AMCL localises in this scan.

#include <chrono>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "warehouse_sim/floor_map.hpp"

namespace warehouse_sim
{

namespace
{
struct Pose
{
  double x = 0.0, y = 0.0, yaw = 0.0;
};

Pose compose(const Pose & a, const Pose & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose{a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw};
}

Pose inverse(const Pose & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose{-c * a.x - s * a.y, s * a.x - c * a.y, -a.yaw};
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class FloorLidarSim : public rclcpp::Node
{
public:
  FloorLidarSim()
  : Node("floor_lidar_sim"), rng_(7)
  {
    MapSpec s;
    s.rack.columns = static_cast<int>(declare_parameter("rack.columns", 10));
    s.rack.cell_width = declare_parameter("rack.cell_width", s.rack.cell_width);
    s.rack.x0 = declare_parameter("rack.x0", s.rack.x0);
    s.floor.io_x = declare_parameter("floor.io_x", s.floor.io_x);
    s.floor.lane_y = declare_parameter("floor.lane_y", s.floor.lane_y);
    s.floor.receiving_x = declare_parameter("floor.receiving_x", s.floor.receiving_x);
    s.floor.dispatch_x = declare_parameter("floor.dispatch_x", s.floor.dispatch_x);
    s.bay.half_width = declare_parameter("bay.half_width", s.bay.half_width);
    s.bay.from_y = declare_parameter("bay.from_y", s.bay.from_y);
    s.bay.fence_y = declare_parameter("bay.fence_y", s.bay.fence_y);
    s.bay.wall = declare_parameter("bay.wall", s.bay.wall);
    solids_ = floor_rects(s);

    frame_ = declare_parameter("frame_id", std::string("laser_frame"));
    increment_ = declare_parameter("angle_increment", 0.0140);   // LD19: ~0.8 deg
    range_min_ = declare_parameter("range_min", 0.05);
    range_max_ = declare_parameter("range_max", 12.0);
    noise_ = std::normal_distribution<double>(0.0, declare_parameter("noise", 0.01));
    const double rate = declare_parameter("rate", 10.0);
    // Where the simulator starts the robot (= the first /sim_initialpose).
    map_odom_ = Pose{declare_parameter("start_x", 0.0), declare_parameter("start_y", 0.0),
      declare_parameter("start_yaw", 0.0)};

    tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
    pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    truth_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/sim/ground_truth", 10);
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/sim_initialpose", 10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {
        // As the simulator does: the robot is now there, odometry runs on.
        const Pose put{m->pose.pose.position.x, m->pose.pose.position.y,
          yaw_of(m->pose.pose.orientation)};
        Pose odom;
        map_odom_ = lookup("odom", "base_footprint", odom) ? compose(put, inverse(odom)) : put;
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] {scan();});
    RCLCPP_INFO(get_logger(), "floor lidar: %zu solids, %.2f deg between rays", solids_.size(),
      increment_ * 180.0 / M_PI);
  }

private:
  bool lookup(const std::string & target, const std::string & source, Pose & out,
    builtin_interfaces::msg::Time * stamp = nullptr)
  {
    try {
      const auto t = tf_->lookupTransform(target, source, tf2::TimePointZero);
      if (stamp != nullptr) {
        *stamp = t.header.stamp;
      }
      out = Pose{t.transform.translation.x, t.transform.translation.y,
        yaw_of(t.transform.rotation)};
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void scan()
  {
    Pose odom, mount;
    // Stamped with the odometry it was cast from, not with now(): the
    // simulator's odometry comes late at times (Python, busy), and a scan
    // stamped later than its pose is a turned scan to AMCL while turning.
    builtin_interfaces::msg::Time at;
    if (!lookup("odom", "base_footprint", odom, &at) || !lookup("base_footprint", frame_, mount)) {
      return;   // the simulator or robot_state_publisher not up yet
    }
    const Pose robot = compose(map_odom_, odom);
    const Pose laser = compose(robot, mount);
    geometry_msgs::msg::PoseStamped truth;
    truth.header.stamp = at;
    truth.header.frame_id = "map";
    truth.pose.position.x = robot.x;
    truth.pose.position.y = robot.y;
    truth.pose.orientation.z = std::sin(robot.yaw / 2.0);
    truth.pose.orientation.w = std::cos(robot.yaw / 2.0);
    truth_pub_->publish(truth);
    sensor_msgs::msg::LaserScan m;
    m.header.stamp = at;
    m.header.frame_id = frame_;
    const int n = static_cast<int>(std::floor(2.0 * M_PI / increment_));
    m.angle_min = static_cast<float>(-M_PI);
    m.angle_increment = static_cast<float>(increment_);
    m.angle_max = static_cast<float>(-M_PI + (n - 1) * increment_);
    m.scan_time = 0.1f;
    m.range_min = static_cast<float>(range_min_);
    m.range_max = static_cast<float>(range_max_);
    m.ranges.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
      const double a = laser.yaw - M_PI + i * increment_;
      const double r = cast_ray(solids_, laser.x, laser.y, a, range_max_);
      m.ranges[static_cast<size_t>(i)] = r < 0.0 ? std::numeric_limits<float>::infinity() :
        static_cast<float>(std::max(range_min_, r + noise_(rng_)));
    }
    pub_->publish(m);
  }

  std::vector<Rect> solids_;
  std::string frame_;
  double increment_ = 0.014, range_min_ = 0.05, range_max_ = 12.0;
  std::mt19937 rng_;
  std::normal_distribution<double> noise_;
  Pose map_odom_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr truth_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace warehouse_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<warehouse_sim::FloorLidarSim>());
  rclcpp::shutdown();
  return 0;
}
