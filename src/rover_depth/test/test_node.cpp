// depth_terrain end to end: a RealSense-like depth image (16-bit millimetres,
// camera info, the URDF's camera pose on TF) in, the calibration, a drop and
// the obstacle cloud in its own frame out.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <memory>
#include <string>

#include "../src/depth_terrain.hpp"
#include "scene.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

namespace
{

constexpr double kDeg = M_PI / 180.0;

sensor_msgs::msg::Image to_msg(const rover_depth::DepthImage & depth)
{
  sensor_msgs::msg::Image image;
  image.header.frame_id = "camera_depth_optical_frame";
  image.width = static_cast<uint32_t>(depth.width);
  image.height = static_cast<uint32_t>(depth.height);
  image.encoding = "16UC1";
  image.step = 2 * image.width;
  image.data.resize(image.step * image.height);
  for (size_t i = 0; i < depth.depth.size(); ++i) {
    const auto mm = static_cast<uint16_t>(std::lround(depth.depth[i] * 1000.0f));
    std::memcpy(&image.data[2 * i], &mm, 2);
  }
  return image;
}

double field(const std::string & json, const std::string & key)
{
  const auto at = json.find(key);
  if (at == std::string::npos) {
    return NAN;
  }
  double v = NAN;
  std::sscanf(json.c_str() + at + key.size(), "%lf", &v);
  return v;
}

class Ros : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

}  // namespace

// A wall close ahead fills the picture: 100 000 points would be lost on the way.
TEST(Thin, OnePointPerCell)
{
  std::vector<rover_depth::lie::Vec3> wall;
  for (int i = 0; i < 400; ++i) {
    for (int j = 0; j < 240; ++j) {
      wall.emplace_back(0.5, -0.5 + i * 0.0025, j * 0.0015);
    }
  }
  const auto out = rover_depth::detail::thin(wall, 0.02);
  EXPECT_GT(out.size(), 800u);      // 1.0 x 0.36 m in 2 cm cells
  EXPECT_LT(out.size(), 1100u);
  EXPECT_EQ(rover_depth::detail::thin(wall, 0.0).size(), wall.size());
  // either side of zero is not the same cell
  EXPECT_EQ(rover_depth::detail::thin({{0.005, 0, 0}, {-0.005, 0, 0}}, 0.02).size(), 2u);
}

TEST_F(Ros, MeasuresTheCameraAndFindsTheEdge)
{
  auto node = std::make_shared<rover_depth::DepthTerrain>(
    rclcpp::NodeOptions().parameter_overrides({{"rate", 200.0}}));
  auto io = rclcpp::Node::make_shared("test_io");

  // The URDF says: level, 20.5 cm up. In truth it looks 2 deg down.
  const scene::SE3 urdf = scene::camera_pose(0.246, 0.0175, 0.205, 0.0, 0.0);
  scene::Camera cam;
  cam.pose = scene::camera_pose(0.246, 0.0175, 0.205, 2.0 * kDeg, 0.0);
  cam.noise = 0.002;
  // The floor ends 1.2 m ahead; 60 cm below, the lower floor.
  const auto depth = scene::render_image(
    {scene::floor_until(1.2), scene::Box{scene::Vec3(1.2, -5, -1), scene::Vec3(10, 5, -0.6)}}, cam);

  tf2_ros::StaticTransformBroadcaster tf(io);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = io->now();
  t.header.frame_id = "base_footprint";
  t.child_frame_id = "camera_depth_optical_frame";
  t.transform = rover_depth::detail::to_msg(urdf);
  tf.sendTransform(t);

  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = "camera_depth_optical_frame";
  info.width = static_cast<uint32_t>(depth.width);
  info.height = static_cast<uint32_t>(depth.height);
  info.k = {depth.fx, 0.0, depth.cx, 0.0, depth.fy, depth.cy, 0.0, 0.0, 1.0};
  sensor_msgs::msg::Image image;
  image.header.frame_id = "camera_depth_optical_frame";
  image.width = info.width;
  image.height = info.height;
  image.encoding = "16UC1";
  image.step = 2 * image.width;
  image.data.resize(image.step * image.height);
  for (size_t i = 0; i < depth.depth.size(); ++i) {
    const auto mm = static_cast<uint16_t>(std::lround(depth.depth[i] * 1000.0f));
    std::memcpy(&image.data[2 * i], &mm, 2);
  }

  auto info_pub = io->create_publisher<sensor_msgs::msg::CameraInfo>(
    "/camera/camera/depth/camera_info", 10);
  auto image_pub = io->create_publisher<sensor_msgs::msg::Image>(
    "/camera/camera/depth/image_rect_raw", 10);
  std::string status;
  std::string cloud_frame;
  size_t cloud_points = 0;
  auto status_sub = io->create_subscription<std_msgs::msg::String>("/depth/terrain", 10,
      [&](std_msgs::msg::String::SharedPtr m) {status = m->data;});
  auto cloud_sub = io->create_subscription<sensor_msgs::msg::PointCloud2>("/depth/obstacles",
      rclcpp::SensorDataQoS(), [&](sensor_msgs::msg::PointCloud2::SharedPtr m) {
        cloud_frame = m->header.frame_id;
        cloud_points = m->width;
      });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(io);
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  while (std::chrono::steady_clock::now() < until) {
    info.header.stamp = image.header.stamp = io->now();
    info_pub->publish(info);
    image_pub->publish(image);
    exec.spin_some(std::chrono::milliseconds(20));
    if (field(status, "\"frames\":") >= 30 && std::isfinite(field(status, "\"drop\":{\"dist\":"))) {
      break;
    }
  }
  ASSERT_FALSE(status.empty()) << "no /depth/terrain";
  EXPECT_NEAR(field(status, "\"pitch_deg\":"), 2.0, 0.2) << status;
  EXPECT_NEAR(field(status, "\"roll_deg\":"), 0.0, 0.2) << status;
  EXPECT_NEAR(field(status, "\"dz_cm\":"), 0.0, 0.3) << status;
  const double drop = field(status, "\"drop\":{\"dist\":");
  EXPECT_GE(drop, 1.19) << status;
  EXPECT_LT(drop, 1.45) << status;
  EXPECT_NEAR(field(status, "\"depth\":"), 0.6, 0.05) << status;
  EXPECT_EQ(cloud_frame, "camera_terrain");
  EXPECT_GT(cloud_points, 20u);
}

TEST_F(Ros, AnEdgeBehindTheRobotStaysInTheObstacles)
{
  // The 2026-12-10 Gazebo case: the rover saw a 0.5 m edge, turned its back
  // to it, a recovery cleared the costmaps and backed up over it. Now the
  // edge's marks stay in /depth/obstacles while the camera looks away.
  auto node = std::make_shared<rover_depth::DepthTerrain>(
    rclcpp::NodeOptions().parameter_overrides({{"rate", 200.0}}));
  auto io = rclcpp::Node::make_shared("test_io_edge");
  const scene::SE3 mount = scene::camera_pose(0.246, 0.0175, 0.205, 0.0, 0.0);
  scene::Camera cam;
  cam.pose = mount;
  cam.noise = 0.002;
  const auto edge = scene::render_image(
    {scene::floor_until(1.2), scene::Box{scene::Vec3(1.2, -5, -1), scene::Vec3(10, 5, -0.6)}}, cam);
  const auto flat = scene::render_image({scene::floor_until(10.0)}, cam);

  tf2_ros::StaticTransformBroadcaster mount_tf(io);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = io->now();
  t.header.frame_id = "base_footprint";
  t.child_frame_id = "camera_depth_optical_frame";
  t.transform = rover_depth::detail::to_msg(mount);
  mount_tf.sendTransform(t);
  tf2_ros::TransformBroadcaster odom_tf(io);
  geometry_msgs::msg::TransformStamped o;
  o.header.frame_id = "odom";
  o.child_frame_id = "base_footprint";
  o.transform.rotation.w = 1.0;

  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = "camera_depth_optical_frame";
  info.width = static_cast<uint32_t>(edge.width);
  info.height = static_cast<uint32_t>(edge.height);
  info.k = {edge.fx, 0.0, edge.cx, 0.0, edge.fy, edge.cy, 0.0, 0.0, 1.0};
  auto info_pub = io->create_publisher<sensor_msgs::msg::CameraInfo>(
    "/camera/camera/depth/camera_info", 10);
  auto image_pub = io->create_publisher<sensor_msgs::msg::Image>(
    "/camera/camera/depth/image_rect_raw", 10);
  std::string status;
  size_t cloud_points = 0;
  auto status_sub = io->create_subscription<std_msgs::msg::String>("/depth/terrain", 10,
      [&](std_msgs::msg::String::SharedPtr m) {status = m->data;});
  auto cloud_sub = io->create_subscription<sensor_msgs::msg::PointCloud2>("/depth/obstacles",
      rclcpp::SensorDataQoS(), [&](sensor_msgs::msg::PointCloud2::SharedPtr m) {
        cloud_points = m->width;
      });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(io);

  auto run = [&](sensor_msgs::msg::Image image, double seconds, auto done) {
      const auto until = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<int>(seconds * 1000));
      while (std::chrono::steady_clock::now() < until) {
        o.header.stamp = info.header.stamp = image.header.stamp = io->now();
        odom_tf.sendTransform(o);
        info_pub->publish(info);
        image_pub->publish(image);
        exec.spin_some(std::chrono::milliseconds(20));
        if (done()) {
          return;
        }
      }
    };
  // Facing the edge until it is confirmed.
  run(to_msg(edge), 20.0, [&] {
      return field(status, "\"frames\":") >= 30 &&
             std::isfinite(field(status, "\"drop\":{\"dist\":"));
    });
  ASSERT_TRUE(std::isfinite(field(status, "\"drop\":{\"dist\":"))) << status;

  // Turned around: the camera sees only flat floor, the edge is behind.
  o.transform.rotation.w = 0.0;
  o.transform.rotation.z = 1.0;
  status.clear();
  run(to_msg(flat), 3.0, [] {return false;});
  ASSERT_FALSE(status.empty());
  EXPECT_FALSE(std::isfinite(field(status, "\"drop\":{\"dist\":"))) << status;   // not in view
  EXPECT_GT(field(status, "\"drops\":"), 5.0) << status;                         // remembered
  EXPECT_GT(cloud_points, 5u);   // and still in /depth/obstacles
}
