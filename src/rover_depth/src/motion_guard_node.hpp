// Motion guard node: the last check before the motors (motion_guard.hpp says how).
// It runs whatever mode the robot is in: with Nav2 down (no map, "idle")
// nothing else checks the web joystick's commands.
//
//   in    cmd_vel (Twist): every command for the wheels, whoever sends it
//         scan (LaserScan): the lidar
//         camera_topic (PointCloud2, empty: none): rover_depth's
//           /depth/obstacles (sorted, heights from the floor) or a raw cloud
//         /safety/operator_stop (Bool, latched): the panel's STOP, held
//         until its "Davam et"
//         wheel_odom (Odometry): wheel odometry, for the direction watch
//         /drive/reversed (Bool, latched): motor_bridge's drive setting; a
//           change starts the direction watch afresh
//   out   cmd_vel_guarded (Twist): what motor_bridge drives
//         /safety/guard (String, JSON, latched): what is held back and why,
//           for the web panel
//
//         approach_zone (parameter of collision_monitor, e.g.
//           FootprintApproach.enabled): see below
//
// Without fresh lidar points nothing moves; without fresh camera points
// (when it has a camera) nothing drives forward: low things ahead are seen
// by the camera only. Turning on the spot and backing up stay possible.
//
// Touching: Nav2's approach zone gives a collision time of 0 as soon as any
// point is inside the robot's outline (something pressed against it, a
// person leaning on it), and then holds every motion, backing away too. So
// while anything is that close this node switches the zone off and does the
// job itself: it lets through only motions that take the outline away from
// it. Back on once all is 4 cm clear; set again once a second (a restarted
// monitor comes back with the zone on, which is safe).

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_depth/motion_guard.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rover_depth
{

namespace
{

using Clock = std::chrono::steady_clock;

double seconds(Clock::duration d) {return std::chrono::duration<double>(d).count();}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

std::string sensors_text(std::uint8_t by)
{
  if (by == (kLidar | kCamera)) {
    return "lidar+camera";
  }
  return by == kLidar ? "lidar" : by == kCamera ? "camera" : "";
}

std::string num(double v)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.3f", v);
  return buf;
}

}  // namespace

class MotionGuardNode : public rclcpp::Node
{
public:
  explicit MotionGuardNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("motion_guard", options),
    guard_(make_guard()),
    watch_(make_watch()),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
    camera_topic_ = declare_parameter("camera_topic", std::string(""));
    camera_min_ = declare_parameter("camera_min_height", 0.0);
    camera_max_ = declare_parameter("camera_max_height", 1.5);
    camera_cell_ = declare_parameter("camera_cell", 0.04);
    camera_required_ = declare_parameter("camera_required", !camera_topic_.empty());
    // Started without a lidar on purpose (a bench test): it does not hold the robot.
    lidar_required_ = declare_parameter("lidar_required", true);
    lidar_timeout_ = declare_parameter("lidar_timeout", 0.5);
    camera_timeout_ = declare_parameter("camera_timeout", 0.6);
    probe_v_ = declare_parameter("probe_speed", 0.2);
    probe_w_ = declare_parameter("probe_turn", 0.6);
    direction_check_ = declare_parameter("direction_check", true);
    const double status_period = declare_parameter("status_period", 0.2);
    approach_zone_ = declare_parameter("approach_zone", std::string(""));
    if (!approach_zone_.empty()) {
      monitor_ = std::make_shared<rclcpp::AsyncParametersClient>(this,
          declare_parameter("collision_monitor", std::string("/collision_monitor")));
    }

    out_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      declare_parameter("cmd_out", std::string("cmd_vel_guarded")), 10);
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    status_pub_ = create_publisher<std_msgs::msg::String>(
      declare_parameter("status_topic", std::string("/safety/guard")), latched);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      declare_parameter("cmd_in", std::string("cmd_vel")), 10,
      [this](geometry_msgs::msg::Twist::SharedPtr m) {
        in_v_ = m->linear.x;
        in_w_ = m->angular.z;
        in_time_ = Clock::now();
        publish_decision();
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      declare_parameter("scan_topic", std::string("scan")), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr m) {on_scan(*m);});
    if (!camera_topic_.empty()) {
      camera_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        camera_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::SharedPtr m) {on_camera(*m);});
    }
    hold_sub_ = create_subscription<std_msgs::msg::Bool>(
      declare_parameter("hold_topic", std::string("/safety/operator_stop")), latched,
      [this](std_msgs::msg::Bool::SharedPtr m) {
        if (hold_ && !m->data) {
          watch_.reset();   // the operator looked at it and let it go
        }
        hold_ = m->data;
        RCLCPP_INFO(get_logger(), "operator stop: %s", hold_ ? "held" : "released");
        publish_decision();
        publish_status(true);
      });
    reversed_sub_ = create_subscription<std_msgs::msg::Bool>(
      declare_parameter("reversed_topic", std::string("/drive/reversed")), latched,
      [this](std_msgs::msg::Bool::SharedPtr m) {
        if (reversed_known_ && reversed_ != m->data) {
          RCLCPP_INFO(get_logger(), "drive setting changed: direction watch starts afresh");
          watch_.reset();
        }
        reversed_ = m->data;
        reversed_known_ = true;
        publish_status(true);
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declare_parameter("odom_topic", std::string("wheel_odom")), rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr m) {
        odom_ = Pose2{m->pose.pose.position.x, m->pose.pose.position.y,
          yaw_of(m->pose.pose.orientation)};
        odom_time_ = Clock::now();
      });

    timer_ = create_wall_timer(
      std::chrono::duration<double>(status_period), [this] {
        publish_status(false);
        hand_over();
      });
    RCLCPP_INFO(get_logger(),
      "guarding %s -> %s: margin %.2f m, reaction %.2f s; lidar %s; camera %s%s",
      cmd_sub_->get_topic_name(), out_pub_->get_topic_name(), guard_.config().margin,
      guard_.config().reaction, scan_sub_->get_topic_name(),
      camera_topic_.empty() ? "none" : camera_topic_.c_str(),
      camera_required_ ? " (required for forward)" : "");
  }

private:
  MotionGuard make_guard()
  {
    const std::string footprint = declare_parameter("footprint", std::string(""));
    if (footprint.empty()) {
      throw std::invalid_argument("motion_guard: the footprint parameter is required");
    }
    GuardConfig cfg;
    cfg.margin = declare_parameter("margin", cfg.margin);
    cfg.reaction = declare_parameter("reaction", cfg.reaction);
    cfg.decel = declare_parameter("decel", cfg.decel);
    cfg.turn_decel = declare_parameter("turn_decel", cfg.turn_decel);
    cfg.inside_ignore = declare_parameter("inside_ignore", cfg.inside_ignore);
    return MotionGuard(parse_footprint(footprint), cfg);
  }

  DirectionWatch make_watch()
  {
    DirectionConfig cfg;
    cfg.axle_shift = declare_parameter("axle_shift", cfg.axle_shift);
    return DirectionWatch(cfg);
  }

  // A 2D pose of `frame` in the base frame (lidar, camera: fixed or slow).
  bool frame_pose(const std::string & frame, geometry_msgs::msg::TransformStamped & out)
  {
    try {
      out = tf_buffer_.lookupTransform(base_frame_, frame, tf2::TimePointZero);
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no transform %s -> %s: %s",
        frame.c_str(), base_frame_.c_str(), e.what());
      return false;
    }
  }

  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    geometry_msgs::msg::TransformStamped t;
    if (!frame_pose(scan.header.frame_id, t)) {
      return;
    }
    const double yaw = yaw_of(t.transform.rotation);
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double tx = t.transform.translation.x, ty = t.transform.translation.y;
    std::vector<GuardPoint> pts;
    std::vector<Point2> flat;
    pts.reserve(scan.ranges.size());
    flat.reserve(scan.ranges.size());
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < std::max<double>(scan.range_min, 0.05) ||
        r > scan.range_max)
      {
        continue;
      }
      const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double lx = r * std::cos(a), ly = r * std::sin(a);
      const Point2 p{tx + c * lx - s * ly, ty + s * lx + c * ly};
      pts.push_back({p.x, p.y, kLidar});
      flat.push_back(p);
    }
    lidar_ = std::move(pts);
    lidar_time_ = Clock::now();
    if (direction_check_ && seconds(lidar_time_ - odom_time_) < 0.2) {
      const auto motion = watch_.state();
      const auto axle = watch_.axle();
      watch_.feed(flat, odom_, seconds(lidar_time_.time_since_epoch()));
      if (motion != watch_.state() && watch_.state() == DirectionWatch::State::kReversed) {
        const auto fit = watch_.last_fit();
        RCLCPP_ERROR(get_logger(),
          "The robot moves the other way than its wheels say (scan fit %.3f m as told, "
          "%.3f m turned round): the drive's forward/backward setting is wrong. "
          "Holding the robot until it is changed or the operator releases it.",
          fit.first, fit.second);
        publish_status(true);
      }
      if (axle != watch_.axle() && watch_.axle() == DirectionWatch::State::kReversed) {
        RCLCPP_ERROR(get_logger(),
          "The robot turns about the other end of its platform than told: the platform is "
          "mounted turned round under the sensors. Holding the robot until the robot profile "
          "says so or the operator releases it.");
        publish_status(true);
      }
    }
    recheck();
  }

  void on_camera(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    geometry_msgs::msg::TransformStamped t;
    if (!frame_pose(cloud.header.frame_id, t)) {
      return;
    }
    const auto & q = t.transform.rotation;
    // Rotation matrix of the camera frame in the base frame.
    const double r00 = 1 - 2 * (q.y * q.y + q.z * q.z), r01 = 2 * (q.x * q.y - q.z * q.w),
      r02 = 2 * (q.x * q.z + q.y * q.w);
    const double r10 = 2 * (q.x * q.y + q.z * q.w), r11 = 1 - 2 * (q.x * q.x + q.z * q.z),
      r12 = 2 * (q.y * q.z - q.x * q.w);
    const double r20 = 2 * (q.x * q.z - q.y * q.w), r21 = 2 * (q.y * q.z + q.x * q.w),
      r22 = 1 - 2 * (q.x * q.x + q.y * q.y);
    const auto & tr = t.transform.translation;
    std::vector<GuardPoint> pts;
    std::unordered_set<long long> cells;
    if (cloud.width * cloud.height > 0) {
      sensor_msgs::PointCloud2ConstIterator<float> ix(cloud, "x"), iy(cloud, "y"), iz(cloud, "z");
      for (; ix != ix.end(); ++ix, ++iy, ++iz) {
        const double x = *ix, y = *iy, z = *iz;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
          continue;
        }
        const double bz = tr.z + r20 * x + r21 * y + r22 * z;
        if (bz < camera_min_ || bz > camera_max_) {
          continue;
        }
        const double bx = tr.x + r00 * x + r01 * y + r02 * z;
        const double by = tr.y + r10 * x + r11 * y + r12 * z;
        // One point per cell is plenty to keep a clearance.
        const long long key = (static_cast<long long>(std::floor(bx / camera_cell_)) << 32) ^
          (static_cast<long long>(std::floor(by / camera_cell_)) & 0xffffffffLL);
        if (cells.insert(key).second) {
          pts.push_back({bx, by, kCamera});
        }
      }
    }
    camera_ = std::move(pts);
    camera_time_ = Clock::now();
    recheck();
  }

  bool lidar_fresh() const {return seconds(Clock::now() - lidar_time_) < lidar_timeout_;}
  bool camera_fresh() const
  {
    return !camera_topic_.empty() && seconds(Clock::now() - camera_time_) < camera_timeout_;
  }

  std::vector<GuardPoint> points() const
  {
    std::vector<GuardPoint> all;
    if (lidar_fresh()) {
      all = lidar_;
    }
    if (camera_fresh()) {
      all.insert(all.end(), camera_.begin(), camera_.end());
    }
    return all;
  }

  struct Out
  {
    double v = 0.0, w = 0.0;
    std::string why;   // empty: passed as sent
  };

  Out decide_now()
  {
    Out o;
    const double moving = guard_.config().moving;
    if (std::abs(in_v_) <= moving && std::abs(in_w_) <= moving) {
      return o;   // standing: nothing to check
    }
    if (hold_) {
      o.why = "hold";
      return o;
    }
    if (watch_.wrong()) {
      o.why = "direction";
      return o;
    }
    if (lidar_required_ && !lidar_fresh()) {
      o.why = "lidar_missing";
      return o;
    }
    const bool blind = camera_required_ && !camera_fresh();
    const Decision d = decide(guard_, points(), in_v_, in_w_, blind);
    o.v = d.v;
    o.w = d.w;
    if (!d.verdict.ok) {
      const std::string way = in_v_ > moving ? "forward" : in_v_ < -moving ? "backward" :
        in_w_ > 0.0 ? "left" : "right";
      o.why = way + ":" + (d.verdict.by ? sensors_text(d.verdict.by) : "camera_missing") +
        (d.trimmed ? ":turn_only" : "");
      last_clearance_ = d.verdict.clearance;
    }
    return o;
  }

  void publish_decision()
  {
    const Out o = decide_now();
    geometry_msgs::msg::Twist out;
    out.linear.x = o.v;
    out.angular.z = o.w;
    out_pub_->publish(out);
    out_v_ = o.v;
    out_w_ = o.w;
    if (o.why != last_why_) {
      if (!o.why.empty()) {
        RCLCPP_WARN(get_logger(), "held back (%.2f m/s, %.2f rad/s): %s%s", in_v_, in_w_,
          o.why.c_str(), std::isfinite(last_clearance_) ?
          (", " + num(last_clearance_) + " m").c_str() : "");
        refused_ = o.why;
        refused_in_ = {in_v_, in_w_};
        refused_time_ = Clock::now();
      }
      last_why_ = o.why;
      publish_status(true);
    }
  }

  // New sensor data: a command still being followed is checked again at once,
  // not only when its next copy comes in.
  void recheck()
  {
    if ((out_v_ != 0.0 || out_w_ != 0.0) && seconds(Clock::now() - in_time_) < 0.3) {
      const Out o = decide_now();
      if (o.v != out_v_ || o.w != out_w_) {
        publish_decision();
      }
    }
  }

  // Every point, the robot's own outline included (as Nav2 counts them).
  double closest_any() const
  {
    double d = INFINITY;
    for (const GuardPoint & p : points()) {
      d = std::min(d, signed_distance(guard_.footprint(), p.x, p.y));
    }
    return d;
  }

  // Nav2's approach zone off while something touches the outline (top of file).
  void hand_over()
  {
    if (!monitor_) {
      return;
    }
    const double d = closest_any();
    const bool touching = touching_ ? d < 0.04 : d < 0.01;
    if (touching != touching_) {
      RCLCPP_WARN(get_logger(), touching ?
        "something touches the outline (%.3f m): %s off, only motions away from it pass" :
        "outline clear again (%.3f m): %s back on", d, approach_zone_.c_str());
      touching_ = touching;
      zone_sent_ = -1;
      publish_status(true);
    }
    if (!monitor_->service_is_ready()) {
      zone_sent_ = -1;   // set once the monitor is (back) up
      return;
    }
    if (zone_sent_ == (touching_ ? 0 : 1) && ++zone_quiet_ < 5) {
      return;
    }
    zone_quiet_ = 0;
    zone_sent_ = touching_ ? 0 : 1;
    monitor_->set_parameters({rclcpp::Parameter(approach_zone_ + ".enabled", !touching_)});
  }

  void publish_status(bool now)
  {
    const auto pts = points();
    const bool lidar = lidar_fresh();
    const bool blind = camera_required_ && !camera_fresh();
    auto probe = [&](double v, double w) -> std::string {
        if (hold_) {
          return "hold";
        }
        if (watch_.wrong()) {
          return "direction";
        }
        if (lidar_required_ && !lidar) {
          return "lidar_missing";
        }
        const Decision d = decide(guard_, pts, v, w, blind);
        if (d.verdict.ok) {
          return "";
        }
        return d.verdict.by ? sensors_text(d.verdict.by) : "camera_missing";
      };
    const Verdict near = guard_.nearest(pts);
    auto word = [](DirectionWatch::State state) {
        return state == DirectionWatch::State::kReversed ? "reversed" :
               state == DirectionWatch::State::kOk ? "ok" : "unknown";
      };
    const auto fit = watch_.last_fit();
    std::string s = "{\"hold\":" + std::string(hold_ ? "true" : "false") +
      ",\"direction\":\"" + word(watch_.state()) + "\",\"axle\":\"" + word(watch_.axle()) +
      "\",\"fit\":[" + num(fit.first) + "," +
      num(fit.second) + "],\"reversed\":" +
      (reversed_known_ ? (reversed_ ? "true" : "false") : "null") +
      ",\"lidar\":" + (lidar ? "true" : "false") +
      ",\"camera\":" + (camera_topic_.empty() ? "null" : camera_fresh() ? "true" : "false") +
      ",\"touching\":" + (touching_ ? "true" : "false") +
      ",\"blocked\":{\"forward\":\"" + probe(probe_v_, 0.0) + "\",\"backward\":\"" +
      probe(-probe_v_, 0.0) + "\",\"left\":\"" + probe(0.0, probe_w_) + "\",\"right\":\"" +
      probe(0.0, -probe_w_) + "\"},\"nearest\":";
    if (std::isfinite(near.clearance)) {
      s += "{\"dist\":" + num(near.clearance) + ",\"x\":" + num(near.x) + ",\"y\":" +
        num(near.y) + ",\"sensor\":\"" + sensors_text(near.by) + "\"}";
    } else {
      s += "null";
    }
    const double since = seconds(Clock::now() - refused_time_);
    s += ",\"refused\":";
    if (!refused_.empty() && since < 3.0) {
      s += "{\"why\":\"" + refused_ + "\",\"cmd\":[" + num(refused_in_.first) + "," +
        num(refused_in_.second) + "],\"ago\":" + num(since) + "}";
    } else {
      s += "null";
    }
    s += "}";
    const double quiet = seconds(Clock::now() - status_time_);
    if (now || s != status_ || quiet > 1.0) {
      std_msgs::msg::String msg;
      msg.data = s;
      status_pub_->publish(msg);
      status_ = s;
      status_time_ = Clock::now();
    }
  }

  MotionGuard guard_;
  DirectionWatch watch_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::string base_frame_, camera_topic_;
  double camera_min_ = 0.0, camera_max_ = 1.5, camera_cell_ = 0.04;
  bool camera_required_ = false, lidar_required_ = true;
  double lidar_timeout_ = 0.5, camera_timeout_ = 0.6;
  double probe_v_ = 0.2, probe_w_ = 0.6;
  bool direction_check_ = true;

  std::vector<GuardPoint> lidar_, camera_;
  Clock::time_point lidar_time_{}, camera_time_{}, odom_time_{}, in_time_{};
  Clock::time_point refused_time_{}, status_time_{};
  Pose2 odom_;
  double in_v_ = 0.0, in_w_ = 0.0, out_v_ = 0.0, out_w_ = 0.0;
  double last_clearance_ = NAN;
  bool hold_ = false, reversed_ = false, reversed_known_ = false;
  std::string last_why_, refused_, status_;
  std::pair<double, double> refused_in_{0.0, 0.0};
  std::string approach_zone_;
  bool touching_ = false;
  int zone_sent_ = -1, zone_quiet_ = 0;   // -1 unknown, 0 off, 1 on; timer ticks since
  rclcpp::AsyncParametersClient::SharedPtr monitor_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr out_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr camera_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hold_sub_, reversed_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_depth
