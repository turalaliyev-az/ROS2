// Depth terrain: the RealSense depth image, read for driving.
//
//   in    depth image + camera info (the RealSense driver), TF base_footprint <- camera (URDF)
//   out   TF base_footprint -> camera_terrain   the camera as measured from the floor,
//                                               every frame (floor_calib: SO(3) x R)
//         /depth/obstacles   PointCloud2 (camera_terrain): obstacles up to the robot's
//                            height, and drop marks where the floor is missing
//         /depth/floor       PointCloud2 (camera_terrain): the floor, to clear the costmaps
//         /depth/terrain     String JSON, 2 Hz: the calibration, the nearest drop,
//                            threshold, obstacle, stairs, the narrowest opening ahead
//                            against the robot's width, what it passes under
//
// The clouds are in camera_terrain, a frame at the camera's measured pose, so
// the costmaps cast their clearing rays from where the camera really is.

#pragma once

#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_depth/floor_calib.hpp"
#include "rover_depth/lie.hpp"
#include "rover_depth/terrain.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace rover_depth
{

using lie::SE3;
using lie::Vec3;

namespace detail
{

inline SE3 from_msg(const geometry_msgs::msg::Transform & t)
{
  SE3 T;
  const Eigen::Quaterniond q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
  T.R = q.normalized().toRotationMatrix();
  T.t = Vec3(t.translation.x, t.translation.y, t.translation.z);
  return T;
}

inline geometry_msgs::msg::Transform to_msg(const SE3 & T)
{
  geometry_msgs::msg::Transform m;
  const Eigen::Quaterniond q(T.R);
  m.rotation.w = q.w();
  m.rotation.x = q.x();
  m.rotation.y = q.y();
  m.rotation.z = q.z();
  m.translation.x = T.t.x();
  m.translation.y = T.t.y();
  m.translation.z = T.t.z();
  return m;
}

inline sensor_msgs::msg::PointCloud2 cloud(
  const std::vector<Vec3> & pts, const SE3 & to_frame, const std_msgs::msg::Header & header)
{
  sensor_msgs::msg::PointCloud2 m;
  m.header = header;
  m.height = 1;
  m.width = static_cast<uint32_t>(pts.size());
  m.is_bigendian = false;
  m.is_dense = true;
  m.point_step = 12;
  m.row_step = m.point_step * m.width;
  for (const char * name : {"x", "y", "z"}) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = static_cast<uint32_t>(4 * m.fields.size());
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    m.fields.push_back(f);
  }
  m.data.resize(m.row_step);
  uint8_t * out = m.data.data();
  for (const Vec3 & p : pts) {
    const Vec3 q = to_frame * p;
    const float xyz[3] = {static_cast<float>(q.x()), static_cast<float>(q.y()),
      static_cast<float>(q.z())};
    std::memcpy(out, xyz, sizeof(xyz));
    out += 12;
  }
  return m;
}

// One point per cell of `size` metres: what stands there matters, not how many pixels it fills. A wall half
// a metre ahead is 100 000 pixels, more than 1 MB; messages that large were lost on the way (Gazebo arena,
// 2026-12-16: a third of them always, all of them for up to 9 s near a wall), and the collision monitor
// stops the robot when its camera falls silent.
inline std::vector<Vec3> thin(const std::vector<Vec3> & pts, double size)
{
  if (size <= 0.0) {
    return pts;
  }
  std::unordered_set<int64_t> taken;
  taken.reserve(4096);
  std::vector<Vec3> out;
  for (const Vec3 & p : pts) {
    const auto cell = [size](double v) {
        return static_cast<int64_t>(std::floor(v / size)) & 0x1FFFFF;
      };
    if (taken.insert(cell(p.x()) << 42 | cell(p.y()) << 21 | cell(p.z())).second) {
      out.push_back(p);
    }
  }
  return out;
}

// A number for JSON (infinite: null), rounded.
inline std::string num(double v, int digits = 3)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  std::ostringstream s;
  s.setf(std::ios::fixed);
  s.precision(digits);
  s << v;
  return s.str();
}

inline std::string json_string(const std::string & s)
{
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out + "\"";
}

}  // namespace detail

class DepthTerrain : public rclcpp::Node
{
public:
  explicit DepthTerrain(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("depth_terrain", options)
  {
    base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    vote_ = DropVote(0.05, static_cast<int>(declare_parameter("vote_frames", 3)),
        static_cast<int>(declare_parameter("vote_need", 2)));
    // Obstacles out of the camera's sight (too near, or turned away) stay in
    // /depth/obstacles while near: the collision monitor has no memory.
    memory_on_ = declare_parameter("memory", true);
    ObstacleMemory::Config mc;
    mc.radius = declare_parameter("memory_radius", mc.radius);
    mc.max_age = declare_parameter("memory_max_age", mc.max_age);
    mc.min_height = declare_parameter("memory_min_height", mc.min_height);
    mc.front = declare_parameter("body_front", mc.front);
    mc.back = declare_parameter("body_back", mc.back);
    terrain_frame_ = declare_parameter("terrain_frame", std::string("camera_terrain"));
    const double rate = declare_parameter("rate", 15.0);
    period_ = rclcpp::Duration::from_seconds(1.0 / std::max(rate, 1.0));
    calibrate_ = declare_parameter("calibrate", true);
    // Drop marks into /depth/obstacles (so Nav2 avoids them); false: reported only.
    publish_drops_ = declare_parameter("publish_drops", true);
    floor_stride_ = static_cast<int>(declare_parameter("floor_stride", 4));
    // m: /depth/obstacles and /depth/floor carry one point per cell this large
    // (0: every one); the collision monitor and the costmaps need no more.
    obstacle_cell_ = declare_parameter("obstacle_cell", 0.02);
    floor_cell_ = declare_parameter("floor_cell", 0.04);
    // How far one frame's floor may differ from the running estimate and still
    // be trusted for that frame (see FrameGate).
    FrameGate gate;
    gate.angle = declare_parameter("max_jump_angle", gate.angle);
    gate.height = declare_parameter("max_jump_height", gate.height);
    floor_ = FloorTracker(FloorCalibConfig{}, gate);

    TerrainConfig & t = terrain_;
    t.half_width = declare_parameter("half_width", t.half_width);
    t.padding = declare_parameter("padding", t.padding);
    t.robot_height = declare_parameter("robot_height", t.robot_height);
    t.floor_tol = declare_parameter("floor_tol", t.floor_tol);
    t.max_step = declare_parameter("max_step", t.max_step);
    t.min_drop = declare_parameter("min_drop", t.min_drop);
    t.min_depth = declare_parameter("min_depth", t.min_depth);
    t.max_depth = declare_parameter("max_depth", t.max_depth);
    t.max_range = declare_parameter("max_range", t.max_range);
    t.no_return_is_drop = declare_parameter("no_return_is_drop", t.no_return_is_drop);
    t.no_return_range = declare_parameter("no_return_range", t.no_return_range);
    t.stereo_baseline = declare_parameter("stereo_baseline", t.stereo_baseline);
    t.band_margin = declare_parameter("band_margin", t.band_margin);
    t.reject_reflections = declare_parameter("reject_reflections", t.reject_reflections);
    t.min_support = static_cast<int>(declare_parameter("min_support", t.min_support));
    t.corridor_to = declare_parameter("corridor_to", t.corridor_to);
    t.stride = static_cast<int>(declare_parameter("stride", 1));
    mc.half_width = t.half_width + t.padding;
    memory_ = ObstacleMemory(mc);
    // Confirmed drops are remembered longer and further: an edge does not
    // move, and the camera only looks ahead. On 2026-12-10 in the Gazebo hall
    // the rover stood with a 0.5 m edge behind it; a recovery cleared the
    // costmaps (the edge's marks with them), backed up blind and went over.
    // Remembered marks come back in /depth/obstacles every frame.
    drop_memory_on_ = declare_parameter("drop_memory", true);
    ObstacleMemory::Config dc = mc;
    dc.radius = declare_parameter("drop_memory_radius", 2.5);
    dc.max_age = declare_parameter("drop_memory_max_age", 600.0);
    drop_memory_ = ObstacleMemory(dc);

    tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    obstacles_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/depth/obstacles",
        rclcpp::SensorDataQoS());
    floor_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/depth/floor",
        rclcpp::SensorDataQoS());
    status_pub_ = create_publisher<std_msgs::msg::String>("/depth/terrain", 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      declare_parameter("info_topic", std::string("/camera/camera/depth/camera_info")),
      rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::SharedPtr m) {info_ = m;});
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      declare_parameter("depth_topic", std::string("/camera/camera/depth/image_rect_raw")),
      rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::SharedPtr m) {on_depth(*m);});
  }

private:
  bool to_image(const sensor_msgs::msg::Image & m, DepthImage & img)
  {
    if (!info_ || info_->k[0] <= 0.0) {
      return false;
    }
    img.width = static_cast<int>(m.width);
    img.height = static_cast<int>(m.height);
    // The intrinsics of the image as sent (the driver's decimation scales both alike).
    const double sx = info_->width > 0 ? static_cast<double>(m.width) / info_->width : 1.0;
    const double sy = info_->height > 0 ? static_cast<double>(m.height) / info_->height : 1.0;
    img.fx = info_->k[0] * sx;
    img.fy = info_->k[4] * sy;
    img.cx = info_->k[2] * sx;
    img.cy = info_->k[5] * sy;
    img.depth.resize(static_cast<size_t>(m.width) * m.height);
    if (m.encoding == "16UC1" || m.encoding == "mono16") {
      for (uint32_t v = 0; v < m.height; ++v) {
        const uint8_t * row = m.data.data() + static_cast<size_t>(v) * m.step;
        for (uint32_t u = 0; u < m.width; ++u) {
          uint16_t mm;
          std::memcpy(&mm, row + 2 * u, 2);
          img.depth[static_cast<size_t>(v) * m.width + u] = 0.001f * static_cast<float>(mm);
        }
      }
    } else if (m.encoding == "32FC1") {
      for (uint32_t v = 0; v < m.height; ++v) {
        std::memcpy(&img.depth[static_cast<size_t>(v) * m.width],
          m.data.data() + static_cast<size_t>(v) * m.step, 4 * m.width);
      }
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "depth encoding %s not handled",
        m.encoding.c_str());
      return false;
    }
    return true;
  }

  void on_depth(const sensor_msgs::msg::Image & m)
  {
    const rclcpp::Time stamp(m.header.stamp);
    if (last_ && stamp - *last_ < period_) {
      return;
    }
    last_ = stamp;
    if (!nominal_) {
      try {
        nominal_ = detail::from_msg(tf_->lookupTransform(base_frame_, m.header.frame_id,
            tf2::TimePointZero).transform);
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "no camera pose yet: %s",
          e.what());
        return;
      }
    }
    DepthImage img;
    if (!to_image(m, img)) {
      return;
    }

    // The camera's pose: measured from the floor this frame if that agrees with
    // the running estimate, else the running estimate itself.
    SE3 pose = *nominal_;
    if (calibrate_) {
      const auto pts = image_points(img, 2, terrain_.min_depth, terrain_.max_depth);
      pose = floor_.update(pts, *nominal_);
      check_mount(pts);
    }

    TerrainResult res = analyse(img, pose, terrain_);
    const SE3 odom_base = odom_pose(m.header.stamp);
    confirm_drops(res, odom_base);
    std::vector<Vec3> remembered;
    if (memory_on_) {
      std::vector<Vec3> seen;
      seen.reserve(res.obstacles.size());
      for (const Vec3 & p : res.obstacles) {
        seen.push_back(odom_base * p);
      }
      const SE3 T_cf = (odom_base * pose).inverse();
      const SE3 base_odom = odom_base.inverse();
      for (const Vec3 & q : memory_.update(stamp.seconds(), seen, [&](const Vec3 & p) {
          return in_view(img, T_cf, p, terrain_.min_depth);
        }, odom_base))
      {
        remembered.push_back(base_odom * q);
      }
    }
    std::vector<Vec3> remembered_drops;
    if (publish_drops_ && drop_memory_on_) {
      std::vector<Vec3> seen;
      seen.reserve(res.drops.size());
      for (const Vec3 & p : res.drops) {
        seen.push_back(odom_base * p);
      }
      const SE3 T_cf = (odom_base * pose).inverse();
      const SE3 base_odom = odom_base.inverse();
      for (const Vec3 & q : drop_memory_.update(stamp.seconds(), seen, [&](const Vec3 & p) {
          return in_view(img, T_cf, p, terrain_.min_depth);
        }, odom_base))
      {
        remembered_drops.push_back(base_odom * q);
      }
    }
    memory_drops_ = static_cast<int>(remembered_drops.size());
    memory_points_ = static_cast<int>(remembered.size());
    memory_dist_ = TerrainReport::kNone;
    for (const Vec3 & p : remembered) {
      memory_dist_ = std::min(memory_dist_, std::hypot(p.x(), p.y()));
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = m.header.stamp;
    tf.header.frame_id = base_frame_;
    tf.child_frame_id = terrain_frame_;
    tf.transform = detail::to_msg(pose);
    broadcaster_->sendTransform(tf);

    std_msgs::msg::Header h;
    h.stamp = m.header.stamp;
    h.frame_id = terrain_frame_;
    const SE3 to_terrain = pose.inverse();
    std::vector<Vec3> marks = res.obstacles;
    marks.insert(marks.end(), remembered.begin(), remembered.end());
    if (publish_drops_) {
      marks.insert(marks.end(), res.drops.begin(), res.drops.end());
      marks.insert(marks.end(), remembered_drops.begin(), remembered_drops.end());
    }
    obstacles_pub_->publish(detail::cloud(detail::thin(marks, obstacle_cell_), to_terrain, h));
    std::vector<Vec3> floor;
    floor.reserve(res.floor.size() / static_cast<size_t>(floor_stride_) + 1);
    for (size_t i = 0; i < res.floor.size(); i += static_cast<size_t>(floor_stride_)) {
      floor.push_back(res.floor[i]);
    }
    floor_pub_->publish(detail::cloud(detail::thin(floor, floor_cell_), to_terrain, h));

    const auto now = std::chrono::steady_clock::now();
    if (now - last_status_ >= std::chrono::milliseconds(500)) {
      last_status_ = now;
      publish_status(res.report);
    }
  }

  // The calibration has not worked for a while: is the camera somewhere else
  // than the profile says? Twice a second, this fit is a wide one.
  void check_mount(const std::vector<Vec3> & pts)
  {
    const auto now = std::chrono::steady_clock::now();
    if (floor_.ok()) {
      last_floor_ = now;
      mount_.reset();
      return;
    }
    if (last_floor_ == std::chrono::steady_clock::time_point{}) {
      last_floor_ = now;   // the first frame
    }
    if (now - last_floor_ < std::chrono::seconds(5) ||
      now - last_mount_look_ < std::chrono::milliseconds(500))
    {
      return;
    }
    last_mount_look_ = now;
    mount_.update(pts, *nominal_);
  }

  // "mount": null while the camera is where the profile says (or it is not known).
  std::string mount_json() const
  {
    MountCheck::Result m;
    if (!nominal_ || !mount_.found(m)) {
      return ",\"mount\":null";
    }
    const double rad2deg = 180.0 / M_PI;
    std::ostringstream j;
    j << ",\"mount\":{\"height\":" << detail::num(m.height, 3)
      << ",\"profile_height\":" << detail::num(nominal_->t.z(), 3)
      << ",\"roll_deg\":" << detail::num(m.roll * rad2deg, 1)
      << ",\"pitch_deg\":" << detail::num(m.pitch * rad2deg, 1) << "}";
    return j.str();
  }

  // Keep only drops that held still over the last frames (in the odometry
  // frame, so the robot's motion does not move them); the report follows.
  // Odometry at the frame's time, else its latest (never waited for: at
  // 0.5 m/s a 30 ms lag is 1.5 cm, inside the cells used); identity if there
  // is none at all, the robot taken as standing.
  SE3 odom_pose(const builtin_interfaces::msg::Time & stamp)
  {
    SE3 odom_base;
    try {
      if (tf_->canTransform(odom_frame_, base_frame_, rclcpp::Time(stamp))) {
        odom_base = detail::from_msg(tf_->lookupTransform(odom_frame_, base_frame_,
            rclcpp::Time(stamp)).transform);
      } else {
        odom_base = detail::from_msg(tf_->lookupTransform(odom_frame_, base_frame_,
            tf2::TimePointZero).transform);
      }
    } catch (const tf2::TransformException &) {
    }
    return odom_base;
  }

  void confirm_drops(TerrainResult & res, const SE3 & odom_base)
  {
    std::vector<Vec3> world;
    world.reserve(res.drops.size());
    for (const Vec3 & d : res.drops) {
      world.push_back(odom_base * d);
    }
    const std::vector<bool> ok = vote_.update(world);
    std::vector<Vec3> kept;
    TerrainReport & r = res.report;
    r.drop_dist = TerrainReport::kNone;
    for (size_t i = 0; i < ok.size(); ++i) {
      if (!ok[i]) {
        continue;
      }
      const Vec3 & d = res.drops[i];
      kept.push_back(d);
      const double dist = std::hypot(d.x(), d.y());
      if (dist < r.drop_dist) {
        r.drop_dist = dist;
        r.drop_x = d.x();
        r.drop_y = d.y();
      }
    }
    if (kept.empty()) {
      r.drop_depth = 0.0;
      r.drop_seen = false;
      if (r.stairs == Stairs::Down) {
        r.stairs = Stairs::None;
      }
    }
    r.drop_points = static_cast<int>(kept.size());
    res.drops.swap(kept);
  }

  void publish_status(const TerrainReport & r)
  {
    const double rad2deg = 180.0 / M_PI;
    const double need = 2.0 * (terrain_.half_width + terrain_.padding);
    std::ostringstream j;
    j << "{\"calib\":{\"ok\":" << (floor_.ok() ? "true" : "false")
      << ",\"roll_deg\":" << detail::num(floor_.roll() * rad2deg, 2)
      << ",\"pitch_deg\":" << detail::num(floor_.pitch() * rad2deg, 2)
      << ",\"dz_cm\":" << detail::num(floor_.dz() * 100.0, 1)
      << ",\"rms_cm\":" << detail::num(floor_.rms() * 100.0, 1)
      << ",\"frames\":" << floor_.frames()
      << ",\"why\":" << detail::json_string(floor_.why()) << "}"
      << mount_json()
      << ",\"drop\":{\"dist\":" << detail::num(r.drop_dist) << ",\"x\":" << detail::num(r.drop_x)
      << ",\"y\":" << detail::num(r.drop_y) << ",\"depth\":" << detail::num(r.drop_depth)
      << ",\"seen\":" << (r.drop_seen ? "true" : "false") << "}"
      << ",\"threshold\":{\"dist\":" << detail::num(r.threshold_dist)
      << ",\"height\":" << detail::num(r.threshold_height) << "}"
      << ",\"obstacle\":{\"dist\":" << detail::num(r.obstacle_dist)
      << ",\"height\":" << detail::num(r.obstacle_height) << "}"
      << ",\"stairs\":{\"kind\":\"" << stairs_name(r.stairs) << "\",\"dist\":"
      << detail::num(r.stairs_dist) << ",\"steps\":" << r.stairs_steps << ",\"rise\":"
      << detail::num(r.stairs_rise) << "}"
      << ",\"opening\":{\"width\":" << detail::num(r.opening) << ",\"x\":" << detail::num(r.opening_x)
      << ",\"fits\":" << (r.opening_fits ? "true" : "false") << ",\"needs\":" << detail::num(need)
      << "}"
      << ",\"overhead\":{\"height\":" << detail::num(r.overhead) << ",\"x\":" << detail::num(r.overhead_x)
      << ",\"robot_height\":" << detail::num(terrain_.robot_height) << "}"
      << ",\"memory\":{\"points\":" << memory_points_ << ",\"dist\":"
      << detail::num(memory_dist_) << ",\"drops\":" << memory_drops_ << "}"
      << ",\"points\":{\"floor\":" << r.floor_points << ",\"obstacle\":" << r.obstacle_points
      << ",\"drop\":" << r.drop_points << ",\"reflection\":" << r.reflection_points << "}}";
    std_msgs::msg::String s;
    s.data = j.str();
    status_pub_->publish(s);
  }

  std::string base_frame_, odom_frame_, terrain_frame_;
  DropVote vote_;
  bool memory_on_ = true;
  ObstacleMemory memory_;
  bool drop_memory_on_ = true;
  ObstacleMemory drop_memory_;
  int memory_drops_ = 0;
  int memory_points_ = 0;
  double memory_dist_ = TerrainReport::kNone;
  rclcpp::Duration period_{0, 0};
  std::optional<rclcpp::Time> last_;
  bool calibrate_ = true;
  bool publish_drops_ = true;
  int floor_stride_ = 4;
  double obstacle_cell_ = 0.02, floor_cell_ = 0.04;
  FloorTracker floor_;   // the camera's pose, measured from the floor
  MountCheck mount_;     // ... and how far the profile is off, if too far for that
  std::chrono::steady_clock::time_point last_mount_look_{}, last_floor_{};
  TerrainConfig terrain_;
  std::optional<SE3> nominal_;
  std::chrono::steady_clock::time_point last_status_{};
  sensor_msgs::msg::CameraInfo::SharedPtr info_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacles_pub_, floor_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
};

}  // namespace rover_depth
