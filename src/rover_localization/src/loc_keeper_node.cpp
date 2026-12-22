// loc_keeper: keeps AMCL on the map in a hall that has changed.
//
//  - Publishes the map AMCL localizes by (map_localization: the saved map,
//    kept up to date, rover_localization/localization_map.hpp) and saves it
//    next to the saved map as <name>.localization.pgm; the saved map itself
//    is never written.
//  - Checks AMCL's pose against a sharp scan match a few times a second
//    (scan_match.hpp). When two trusted matches in a row agree that AMCL is
//    off, it puts AMCL there (initialpose, at the scan's time).
//  - localization/status (JSON): good | checking | corrected | weak | lost,
//    for the web server, which stops a trip when the robot is lost.
//
// A new map on AMCL's map topic does not reset AMCL's particles (Nav2
// Jazzy: handleMapMessage keeps pf_), so the map can be updated while it runs.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <optional>
#include <utility>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "rover_localization/field.hpp"
#include "rover_localization/localization_map.hpp"
#include "rover_localization/scan_match.hpp"

namespace rover_localization
{

namespace
{

Pose2 pose_of(const geometry_msgs::msg::Transform & t)
{
  const auto & q = t.rotation;
  return {t.translation.x, t.translation.y,
    std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
}

GridInfo info_of(const nav_msgs::msg::OccupancyGrid & m)
{
  GridInfo g;
  g.width = static_cast<int>(m.info.width);
  g.height = static_cast<int>(m.info.height);
  g.resolution = m.info.resolution;
  g.origin_x = m.info.origin.position.x;
  g.origin_y = m.info.origin.position.y;
  return g;
}

std::string json_number(double v, int digits = 3)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.*f", digits, v);
  return buf;
}

}  // namespace

class LocKeeper : public rclcpp::Node
{
public:
  LocKeeper()
  : Node("loc_keeper")
  {
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    map_yaml_ = declare_parameter<std::string>("map_yaml", "");
    correct_ = declare_parameter<bool>("correct", true);
    learn_ = declare_parameter<bool>("learn", true);
    match_period_ = declare_parameter<double>("match_period", 0.4);
    max_turn_ = declare_parameter<double>("max_turn_rate", 0.35);
    correct_xy_ = declare_parameter<double>("correct_xy", 0.08);
    // AMCL's broad laser model may settle 2 deg from the sharp fit by itself
    // and be put back every few seconds: corrected only beyond 3 deg.
    correct_yaw_ = declare_parameter<double>("correct_yaw", 0.052);
    agree_xy_ = declare_parameter<double>("agree_xy", 0.05);
    agree_yaw_ = declare_parameter<double>("agree_yaw", 0.026);
    learn_xy_ = declare_parameter<double>("learn_xy", 0.05);
    learn_yaw_ = declare_parameter<double>("learn_yaw", 0.02);
    lost_after_ = declare_parameter<double>("lost_after", 6.0);
    lost_std_xy_ = declare_parameter<double>("lost_std_xy", 0.5);
    lost_std_yaw_ = declare_parameter<double>("lost_std_yaw", 0.35);
    publish_period_ = declare_parameter<double>("publish_period", 10.0);
    min_changes_ = static_cast<int>(declare_parameter<int>("min_changes", 10));
    save_period_ = declare_parameter<double>("save_period", 60.0);
    sigma_ = declare_parameter<double>("field_sigma", 0.05);
    max_points_ = static_cast<int>(declare_parameter<int>("max_points", 360));
    match_cfg_.min_hit_ratio = declare_parameter<double>("min_hit_ratio", match_cfg_.min_hit_ratio);
    match_cfg_.min_drop = declare_parameter<double>("min_drop", match_cfg_.min_drop);
    keep_cfg_.add_after = static_cast<int>(declare_parameter<int>("add_after", keep_cfg_.add_after));
    keep_cfg_.remove_after = static_cast<int>(
      declare_parameter<int>("remove_after", keep_cfg_.remove_after));

    tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      declare_parameter<std::string>("localization_map_topic", "map_localization"), latched);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("localization/status", 10);
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      declare_parameter<std::string>("map_topic", "map"), latched,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {on_map(*m);});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      declare_parameter<std::string>("scan_topic", "scan"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr m) {on_scan(*m);});
    amcl_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "amcl_pose", latched,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {
        const auto & c = m->pose.covariance;
        std_xy_ = std::sqrt(std::max({c[0], c[7], 0.0}));
        std_yaw_ = std::sqrt(std::max(c[35], 0.0));
      });
    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      "localization/cmd", 10, [this](std_msgs::msg::String::SharedPtr m) {on_cmd(m->data);});
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {tick();});
  }

  ~LocKeeper() override
  {
    save();
  }

private:
  double seconds() const {return now().seconds();}

  std::string store_path() const
  {
    if (map_yaml_.empty()) {
      return "";
    }
    const auto dot = map_yaml_.rfind('.');
    return (dot == std::string::npos ? map_yaml_ : map_yaml_.substr(0, dot)) + ".localization";
  }

  void on_map(const nav_msgs::msg::OccupancyGrid & m)
  {
    header_ = m.header;
    header_.frame_id = m.header.frame_id.empty() ? global_frame_ : m.header.frame_id;
    meta_ = m.info;
    lmap_ = std::make_unique<LocalizationMap>(info_of(m), m.data, keep_cfg_);
    std::vector<int8_t> saved;
    if (load(saved, info_of(m)) && lmap_->restore(saved)) {
      RCLCPP_INFO(get_logger(), "map %dx%d: localization map from %s.pgm (%zu cells added, "
                  "%zu gone)", m.info.width, m.info.height, store_path().c_str(),
                  lmap_->added(), lmap_->removed());
    } else {
      RCLCPP_INFO(get_logger(), "map %dx%d: localizing on it as saved", m.info.width,
                  m.info.height);
    }
    saved_changes_ = 0;
    publish_map();
  }

  void publish_map()
  {
    nav_msgs::msg::OccupancyGrid out;
    out.header = header_;
    out.header.stamp = now();
    out.info = meta_;
    out.data = lmap_->map();
    map_pub_->publish(out);
    lmap_->mark_published();
    last_publish_ = seconds();
    field_.build(lmap_->info(), lmap_->map(), sigma_, 0.5);
  }

  void tick()
  {
    if (!lmap_) {
      return;
    }
    const double t = seconds();
    const std::size_t changes = lmap_->changed_since_publish();
    if (changes >= static_cast<std::size_t>(min_changes_) && t - last_publish_ >= publish_period_) {
      publish_map();
      RCLCPP_INFO(get_logger(), "localization map updated: %zu cells changed (%zu added, %zu "
                  "gone in all)", changes, lmap_->added(), lmap_->removed());
      saved_changes_ += changes;
    }
    if (saved_changes_ > 0 && t - last_save_ >= save_period_) {
      save();
    }
  }

  void on_cmd(const std::string & cmd)
  {
    if (!lmap_) {
      return;
    }
    if (cmd == "reset") {
      lmap_->reset();
      const std::string base = store_path();
      if (!base.empty()) {
        std::remove((base + ".pgm").c_str());
        std::remove((base + ".yaml").c_str());
      }
      publish_map();
      saved_changes_ = 0;
      RCLCPP_WARN(get_logger(), "localization map reset to the saved map");
    } else if (cmd == "save") {
      save();
    }
  }

  // ---------------- the localization map on disk ----------------

  // As map_server writes maps (trinary): 0 occupied, 254 free, 205 unknown;
  // the geometry in a comment, so a map of another size is never mixed in.
  void save()
  {
    const std::string base = store_path();
    if (!lmap_ || base.empty() || saved_changes_ == 0) {
      return;
    }
    const GridInfo & g = lmap_->info();
    const std::string tmp = base + ".pgm.tmp";
    {
      std::ofstream f(tmp, std::ios::binary);
      f << "P5\n# rover_localization " << json_number(g.origin_x, 6) << " "
        << json_number(g.origin_y, 6) << " " << json_number(g.resolution, 6) << "\n"
        << g.width << " " << g.height << "\n255\n";
      const auto & cells = lmap_->map();
      std::vector<char> row(static_cast<std::size_t>(g.width));
      for (int y = g.height - 1; y >= 0; --y) {
        for (int x = 0; x < g.width; ++x) {
          const int8_t v = cells[g.index(x, y)];
          row[static_cast<std::size_t>(x)] = static_cast<char>(
            v < 0 ? 205 : (v >= kOccupied ? 0 : 254));
        }
        f.write(row.data(), static_cast<std::streamsize>(row.size()));
      }
      if (!f) {
        RCLCPP_WARN(get_logger(), "cannot write %s", tmp.c_str());
        return;
      }
    }
    std::rename(tmp.c_str(), (base + ".pgm").c_str());
    std::ofstream y(base + ".yaml");
    const auto slash = base.rfind('/');
    y << "image: " << base.substr(slash == std::string::npos ? 0 : slash + 1) << ".pgm\n"
      << "mode: trinary\nresolution: " << json_number(g.resolution, 6) << "\norigin: ["
      << json_number(g.origin_x, 6) << ", " << json_number(g.origin_y, 6) << ", 0.0]\n"
      << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    saved_changes_ = 0;
    last_save_ = seconds();
    RCLCPP_INFO(get_logger(), "localization map saved: %s.pgm", base.c_str());
  }

  bool load(std::vector<int8_t> & cells, const GridInfo & want)
  {
    const std::string base = store_path();
    if (base.empty()) {
      return false;
    }
    std::ifstream f(base + ".pgm", std::ios::binary);
    if (!f) {
      return false;
    }
    std::string magic, hash, tag;
    double ox = 0.0, oy = 0.0, res = 0.0;
    int w = 0, h = 0, maxval = 0;
    f >> magic >> hash >> tag >> ox >> oy >> res >> w >> h >> maxval;
    f.get();
    GridInfo g{w, h, res, ox, oy};
    if (!f || magic != "P5" || tag != "rover_localization" || !g.same(want)) {
      RCLCPP_WARN(get_logger(), "%s.pgm is not of this map: localizing on the saved map",
                  base.c_str());
      return false;
    }
    std::vector<unsigned char> row(static_cast<std::size_t>(w));
    cells.assign(g.size(), -1);
    for (int y = h - 1; y >= 0; --y) {
      f.read(reinterpret_cast<char *>(row.data()), w);
      if (!f) {
        return false;
      }
      for (int x = 0; x < w; ++x) {
        const unsigned char v = row[static_cast<std::size_t>(x)];
        cells[g.index(x, y)] = v == 205 ? -1 : (v < 128 ? 100 : 0);
      }
    }
    return true;
  }

  // ---------------- scans ----------------

  std::optional<Pose2> lookup(const std::string & parent, const std::string & child,
                              const rclcpp::Time & stamp)
  {
    try {
      return pose_of(tf_->lookupTransform(parent, child, stamp,
                                          rclcpp::Duration::from_seconds(0.05)).transform);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    if (!lmap_ || field_.empty()) {
      return;
    }
    const double t = seconds();
    if (t - last_match_ < match_period_ || t < quiet_until_) {
      return;
    }
    const rclcpp::Time stamp(scan.header.stamp);
    if (!laser_in_base_) {
      laser_in_base_ = lookup(base_frame_, scan.header.frame_id, rclcpp::Time(0, 0, stamp.get_clock_type()));
      if (!laser_in_base_) {
        return;
      }
    }
    const auto hint = lookup(global_frame_, base_frame_, stamp);
    const auto odom = lookup(odom_frame_, base_frame_, stamp);
    if (!hint || !odom) {
      return;
    }
    double turn_rate = 0.0;
    if (last_odom_ && t - last_match_ < 2.0) {
      turn_rate = std::abs(wrap(odom->yaw - last_odom_->yaw)) / std::max(t - last_match_, 1e-3);
    }
    last_match_ = t;
    last_odom_ = odom;
    if (turn_rate > max_turn_) {
      return;  // the scan is smeared while turning
    }

    std::vector<Point2> points;
    std::vector<std::size_t> valid;
    const double far = std::min<double>(scan.range_max, 10.0);
    for (std::size_t k = 0; k < scan.ranges.size(); ++k) {
      const double r = scan.ranges[k];
      if (std::isfinite(r) && r >= std::max<double>(scan.range_min, 0.1) && r <= far) {
        valid.push_back(k);
      }
    }
    const std::size_t stride = std::max<std::size_t>(
      1, (valid.size() + static_cast<std::size_t>(max_points_) - 1) /
      static_cast<std::size_t>(max_points_));
    for (std::size_t n = 0; n < valid.size(); n += stride) {
      const std::size_t k = valid[n];
      const double a = scan.angle_min + static_cast<double>(k) * scan.angle_increment;
      const double r = scan.ranges[k];
      points.push_back(transform(*laser_in_base_, {r * std::cos(a), r * std::sin(a)}));
    }
    const MatchResult m = match_scan(field_, points, *hint, match_cfg_);
    const double dx = m.pose.x - hint->x;
    const double dy = m.pose.y - hint->y;
    const double off = std::hypot(dx, dy);
    const double dyaw = wrap(m.pose.yaw - hint->yaw);

    std::string state;
    if (m.trusted && off <= correct_xy_ && std::abs(dyaw) <= correct_yaw_) {
      state = "good";
      candidate_.reset();
    } else if (m.trusted) {
      state = "checking";
      if (candidate_ && t - candidate_time_ < 2.0) {
        // The last trusted fit carried here by odometry: the same place?
        const Pose2 moved = compose(candidate_->first,
                                    compose(inverse(candidate_->second), *odom));
        if (std::hypot(moved.x - m.pose.x, moved.y - m.pose.y) <= agree_xy_ &&
          std::abs(wrap(moved.yaw - m.pose.yaw)) <= agree_yaw_ && correct_)
        {
          put_amcl(m.pose, *odom, off, dyaw, m);
          state = "corrected";
          candidate_.reset();
        }
      }
      if (state == "checking") {
        candidate_ = std::make_pair(m.pose, *odom);
        candidate_time_ = t;
      }
    } else {
      state = "weak";
    }
    // Lost: nothing fits where AMCL has it, nor near it, for a while, or
    // AMCL itself spread out.
    const bool misfit = !m.trusted && m.hint_hit_ratio < 0.25;
    if (!misfit) {
      misfit_since_ = -1.0;
    } else if (misfit_since_ < 0.0) {
      misfit_since_ = t;
    }
    const bool misfit_long = misfit_since_ >= 0.0 && t - misfit_since_ >= lost_after_;
    // AMCL's particles spread out while it drives (20 deg, 0.45 m seen in the
    // changed hall, 2026-12-22) with the scan fitting where it has the robot:
    // spread out and nothing pinned near its pose is lost, spread alone not.
    const bool spread = (std_xy_ > lost_std_xy_ || std_yaw_ > lost_std_yaw_) && !m.trusted;
    if (misfit_long || spread) {
      state = "lost";
    }
    if ((state == "lost") != was_lost_) {
      was_lost_ = state == "lost";
      if (was_lost_) {
        RCLCPP_WARN(get_logger(), "Lost: %s (scan on walls here %.0f%%, best nearby %.0f%%%s; "
                    "AMCL spread %.2f m, %.1f deg)",
                    misfit_long ? "the scan fits nothing near AMCL's pose" : "AMCL spread out",
                    m.hint_hit_ratio * 100.0, m.hit_ratio * 100.0,
                    m.trusted ? ", pinned" : "", std_xy_, std_yaw_ * 180.0 / M_PI);
      } else {
        RCLCPP_INFO(get_logger(), "No longer lost (scan on walls here %.0f%%)",
                    m.hint_hit_ratio * 100.0);
      }
    }

    if (learn_ && state == "good" && off <= learn_xy_ && std::abs(dyaw) <= learn_yaw_) {
      const Pose2 laser = compose(m.pose, *laser_in_base_);
      lmap_->integrate(laser, scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                       scan.range_max, t);
      ++learned_scans_;
    }
    status(state, m, off, dyaw);
  }

  // AMCL (Jazzy) carries an initial pose from its stamp to now() by odometry,
  // but asks for odometry at now(), which is always a little ahead of the
  // latest: the lookup fails and the pose is taken as it is ("Failed to
  // transform initial pose in time"), 0.4 s old, 20 cm behind at 0.5 m/s.
  // So it is carried here, to the latest odometry, and sent stamped then.
  void put_amcl(const Pose2 & at_scan, const Pose2 & odom_at_scan, double off, double dyaw,
                const MatchResult & m)
  {
    Pose2 p = at_scan;
    builtin_interfaces::msg::Time stamp = now();
    try {
      const auto latest = tf_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
      p = compose(at_scan, compose(inverse(odom_at_scan), pose_of(latest.transform)));
      stamp = latest.header.stamp;
    } catch (const tf2::TransformException &) {
    }
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = global_frame_;
    msg.header.stamp = stamp;
    msg.pose.pose.position.x = p.x;
    msg.pose.pose.position.y = p.y;
    msg.pose.pose.orientation.z = std::sin(p.yaw / 2.0);
    msg.pose.pose.orientation.w = std::cos(p.yaw / 2.0);
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05 * 0.05;
    msg.pose.covariance[35] = 0.035 * 0.035;
    pose_pub_->publish(msg);
    ++corrections_;
    quiet_until_ = seconds() + 1.0;   // until AMCL has taken it
    RCLCPP_INFO(get_logger(), "AMCL was %.0f cm, %.1f deg off: put at (%.2f, %.2f, %.1f deg) "
                "(scan on walls %.0f%%)", off * 100.0, dyaw * 180.0 / M_PI, p.x, p.y,
                p.yaw * 180.0 / M_PI, m.hit_ratio * 100.0);
  }

  void status(const std::string & state, const MatchResult & m, double off, double dyaw)
  {
    std::ostringstream s;
    s << "{\"state\": \"" << state << "\", \"trusted\": " << (m.trusted ? "true" : "false")
      << ", \"fit\": " << json_number(m.hit_ratio) << ", \"fit_here\": "
      << json_number(m.hint_hit_ratio) << ", \"off\": " << json_number(off)
      << ", \"off_yaw\": " << json_number(dyaw) << ", \"pinned\": "
      << json_number(m.weakest_drop) << ", \"corrections\": " << corrections_
      << ", \"learned_scans\": " << learned_scans_ << ", \"added\": " << lmap_->added()
      << ", \"gone\": " << lmap_->removed() << ", \"std_xy\": " << json_number(std_xy_)
      << ", \"std_yaw\": " << json_number(std_yaw_) << "}";
    std_msgs::msg::String msg;
    msg.data = s.str();
    status_pub_->publish(msg);
  }

  std::string global_frame_, base_frame_, odom_frame_, map_yaml_;
  bool correct_ = true, learn_ = true;
  double match_period_, max_turn_, correct_xy_, correct_yaw_, agree_xy_, agree_yaw_;
  double learn_xy_, learn_yaw_, lost_after_, lost_std_xy_, lost_std_yaw_;
  double publish_period_, save_period_, sigma_;
  int min_changes_, max_points_;
  MatchConfig match_cfg_;
  KeeperConfig keep_cfg_;

  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std_msgs::msg::Header header_;
  nav_msgs::msg::MapMetaData meta_;
  std::unique_ptr<LocalizationMap> lmap_;
  LikelihoodField field_;
  std::optional<Pose2> laser_in_base_;
  std::optional<Pose2> last_odom_;
  std::optional<std::pair<Pose2, Pose2>> candidate_;   // (fit in map, odom then)
  double candidate_time_ = 0.0;
  double last_match_ = 0.0, quiet_until_ = 0.0, last_publish_ = 0.0, last_save_ = 0.0;
  double misfit_since_ = -1.0;
  bool was_lost_ = false;
  double std_xy_ = 0.0, std_yaw_ = 0.0;
  std::size_t saved_changes_ = 0;
  long corrections_ = 0, learned_scans_ = 0;
};

}  // namespace rover_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rover_localization::LocKeeper>();
  rclcpp::spin(node);
  node.reset();   // saves the localization map
  rclcpp::shutdown();
  return 0;
}
