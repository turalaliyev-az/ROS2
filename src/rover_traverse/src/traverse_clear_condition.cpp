// IsTraverseClear: a BT condition, SUCCESS while the traverse in {path} is
// still clear ahead of the robot (rover_traverse/clearance.hpp), FAILURE when
// it must be drawn again: an obstacle has come nearer than the legs keep,
// there is no path, or no fresh costmap to judge it by.
//
//   <IsTraverseClear path="{path}"/>
//
// The costs along a traverse are recorded the first time it is seen, which
// is the tick after it was drawn (the planner and the straightener used the
// same costmap).
//
// And the robot's outline must fit along the part ahead (fit_from .. fit_horizon
// m from the robot; rover_traverse/footprint_fit.hpp): the planners see only
// the circle inside it. Where it doesn't, seen twice in a row at the same
// place, the place goes on traverse/keep_out (KeepOutLayer in the global
// costmap) and the traverse is drawn again, another way. The outline is the
// one the local costmap publishes, which the controller's collision check uses.
// From the first sight of it {hold} is true (TraverseForGoal stands the robot)
// until a traverse that fits comes, for hold_s at most: then the controller
// tries (and the recoveries, Unwedge first, if it can't). A place nearer to
// the robot than keep_out_off is not marked: the mark must not take in the
// robot itself (it stood in one, 2026-12-22, simulated changed hall).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include "rover_traverse/clearance.hpp"
#include "rover_traverse/footprint_fit.hpp"

namespace rover_traverse
{

class IsTraverseClear : public BT::ConditionNode
{
public:
  IsTraverseClear(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());

    std::string topic = "global_costmap/costmap_raw";
    getInput("costmap_topic", topic);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    // As Nav2's costmap publisher: latched, reliable.
    costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      topic, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](nav2_msgs::msg::Costmap::SharedPtr msg) {
        costmap_msg_ = std::move(msg);
        costmap_received_ = std::chrono::steady_clock::now();
      }, options);

    std::string footprint_topic = "local_costmap/published_footprint";
    std::string keep_out_topic = "/traverse/keep_out";
    getInput("footprint_topic", footprint_topic);
    getInput("keep_out_topic", keep_out_topic);
    getInput("robot_base_frame", base_);
    footprint_sub_ = node_->create_subscription<geometry_msgs::msg::PolygonStamped>(
      footprint_topic, rclcpp::SystemDefaultsQoS(),
      [this](geometry_msgs::msg::PolygonStamped::SharedPtr msg) {take_outline(*msg);}, options);
    keep_out_pub_ = node_->create_publisher<geometry_msgs::msg::PointStamped>(keep_out_topic, 10);
  }

  IsTraverseClear() = delete;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "The traverse being followed"),
      BT::InputPort<int>("comfort_cost", 128, "Cost a leg runs at most (straighten)"),
      BT::InputPort<int>("slack", 20, "Rise in cost tolerated as sensor noise"),
      BT::InputPort<bool>("allow_unknown", true, "Unknown space counts as comfort_cost"),
      BT::InputPort<std::string>("costmap_topic", "global_costmap/costmap_raw",
                                 "nav2_msgs/Costmap the traverse is judged on"),
      BT::InputPort<std::string>("robot_base_frame", "base_footprint", "The robot's frame"),
      BT::InputPort<double>("max_costmap_age", 5.0, "Seconds a costmap may be old"),
      BT::InputPort<double>("max_offset", 0.75,
                            "m the robot may be from its traverse (driven off it by hand)"),
      BT::InputPort<bool>("check_fit", true, "Check the robot's outline fits along it"),
      BT::InputPort<double>("fit_from", 1.0, "m ahead of the robot the outline check starts"),
      BT::InputPort<double>("fit_horizon", 3.0, "m ahead of the robot it ends"),
      BT::InputPort<double>("fit_skip_end", 0.6, "m before the goal left out"),
      BT::InputPort<std::string>("footprint_topic", "local_costmap/published_footprint",
                                 "geometry_msgs/PolygonStamped: the robot's outline"),
      BT::InputPort<std::string>("keep_out_topic", "/traverse/keep_out",
                                 "Where the robot doesn't fit (KeepOutLayer)"),
      BT::InputPort<double>("keep_out_off", 0.8, "m from the robot a place is marked at least"),
      BT::InputPort<double>("hold_s", 6.0, "s the robot stands at most for a traverse that fits"),
      BT::OutputPort<bool>("hold", "The robot should stand: it doesn't fit a little ahead"),
    };
  }

  BT::NodeStatus tick() override
  {
    hold_set_ = false;
    const BT::NodeStatus status = check();
    if (!hold_set_) {
      set_hold(false);    // not judged this time: no reason to stand
    }
    return status;
  }

private:
  BT::NodeStatus check()
  {
    executor_.spin_some();
    const auto & log = node_->get_logger();

    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.size() < 2) {
      return BT::NodeStatus::FAILURE;
    }
    const ClearanceConfig cfg = read_config();

    double max_age = 5.0;
    getInput("max_costmap_age", max_age);
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - costmap_received_).count();
    if (!costmap_msg_ || age > max_age) {
      if (costmap_msg_) {
        RCLCPP_WARN_THROTTLE(log, *node_->get_clock(), 5000,
                             "IsTraverseClear: last costmap %.0f s old; drawing the traverse again",
                             age);
      }
      return BT::NodeStatus::FAILURE;  // none yet: the first tick of the first goal
    }
    if (costmap_msg_ != costmap_used_) {
      costmap_ = to_costmap(*costmap_msg_);
      costmap_used_ = costmap_msg_;
    }

    std::vector<Point> points;
    points.reserve(path.poses.size());
    for (const auto & p : path.poses) {
      points.push_back({p.pose.position.x, p.pose.position.y});
    }
    const std::vector<unsigned char> now = seen_costs(points, *costmap_, cfg);
    const bool fresh = !same_traverse(path);
    if (fresh) {
      drawn_ = now;
      key_ = key_of(path);
    }

    std::size_t from = 0;
    geometry_msgs::msg::PoseStamped robot;
    const bool located = nav2_util::getCurrentPose(robot, *tf_, path.header.frame_id, base_, 0.3);
    if (located) {
      from = nearest(points, robot.pose.position.x, robot.pose.position.y);
      // Far from it (driven away by hand, then the same goal again): the
      // controller would first drive back to it. A new one from here.
      double max_offset = 0.75;
      getInput("max_offset", max_offset);
      const double off = std::hypot(points[from].x - robot.pose.position.x,
                                    points[from].y - robot.pose.position.y);
      if (!fresh && off > max_offset) {
        RCLCPP_INFO(log, "Robot %.2f m off its traverse; drawing it again", off);
        return BT::NodeStatus::FAILURE;
      }
    }
    if (!fresh) {
      const std::size_t blocked = first_blocked(drawn_, now, from, cfg);
      if (blocked < now.size()) {
        RCLCPP_INFO(log, "Traverse blocked at (%.2f, %.2f): cost %d, was %d; drawing it again",
                    points[blocked].x, points[blocked].y, now[blocked],
                    blocked < drawn_.size() ? drawn_[blocked] : -1);
        return BT::NodeStatus::FAILURE;
      }
    }
    bool check_fit = true;
    getInput("check_fit", check_fit);
    if (check_fit && located &&
      !misfit_check(points, from, path.header.frame_id, robot.pose.position.x,
                    robot.pose.position.y))
    {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }

  void set_hold(bool hold)
  {
    hold_set_ = true;
    const auto now = std::chrono::steady_clock::now();
    if (!hold) {
      hold_since_.reset();
    } else if (!hold_since_) {
      hold_since_ = now;
    } else {
      double hold_s = 6.0;
      getInput("hold_s", hold_s);
      if (std::chrono::duration<double>(now - *hold_since_).count() > hold_s) {
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "No traverse the robot fits along: letting it try this one");
        hold = false;
      }
    }
    setOutput("hold", hold);
  }

  // False when the outline doesn't fit ahead, seen twice in a row at the
  // same place (not someone walking past): the place is put on keep_out.
  bool misfit_check(const std::vector<Point> & points, std::size_t from, const std::string & frame,
                    double robot_x, double robot_y)
  {
    std::vector<Point> outline;
    {
      std::lock_guard<std::mutex> lock(outline_mutex_);
      outline = outline_;
    }
    if (outline.size() < 3) {
      set_hold(false);
      return true;
    }
    FitConfig fit;
    getInput("fit_from", fit.skip_start);
    getInput("fit_horizon", fit.horizon);
    getInput("fit_skip_end", fit.skip_end);
    const std::vector<Point> ahead(points.begin() + static_cast<std::ptrdiff_t>(from), points.end());
    const Misfit m = first_misfit(ahead, outline, *costmap_, fit);
    double keep_out_off = 0.8;
    getInput("keep_out_off", keep_out_off);
    if (!m.found || std::hypot(m.x - robot_x, m.y - robot_y) < keep_out_off) {
      last_misfit_.reset();
      set_hold(false);
      return true;
    }
    set_hold(true);
    const bool again = last_misfit_ &&
      std::hypot(last_misfit_->x - m.x, last_misfit_->y - m.y) < 0.3;
    last_misfit_ = m;
    if (!again) {
      return true;
    }
    geometry_msgs::msg::PointStamped spot;
    spot.header.frame_id = frame;
    spot.header.stamp = node_->now();
    spot.point.x = m.x;
    spot.point.y = m.y;
    keep_out_pub_->publish(spot);
    RCLCPP_INFO(node_->get_logger(),
                "Robot doesn't fit %s at (%.2f, %.2f), %.1f m ahead; drawing the traverse another way",
                m.turning ? "turning" : "through", m.x, m.y, m.along);
    return false;
  }

  // The published outline (costmap frame, where the robot stood) back into
  // the robot's frame, at the time it was published.
  void take_outline(const geometry_msgs::msg::PolygonStamped & msg)
  {
    if (msg.polygon.points.size() < 3) {
      return;
    }
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_->lookupTransform(base_, msg.header.frame_id, msg.header.stamp,
                               rclcpp::Duration::from_seconds(0.0));
    } catch (const std::exception &) {
      return;   // the next one
    }
    const auto & q = t.transform.rotation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    std::vector<Point> outline;
    for (const auto & p : msg.polygon.points) {
      outline.push_back({c * p.x - s * p.y + t.transform.translation.x,
                         s * p.x + c * p.y + t.transform.translation.y});
    }
    std::lock_guard<std::mutex> lock(outline_mutex_);
    outline_ = std::move(outline);
  }

  struct Key
  {
    std::size_t size = 0;
    rclcpp::Time stamp;
    Point first{0.0, 0.0};
    Point last{0.0, 0.0};
  };

  ClearanceConfig read_config()
  {
    ClearanceConfig cfg;
    int comfort = cfg.comfort_cost;
    int slack = cfg.slack;
    getInput("comfort_cost", comfort);
    getInput("slack", slack);
    getInput("allow_unknown", cfg.allow_unknown);
    cfg.comfort_cost = static_cast<unsigned char>(std::clamp(comfort, 0, 252));
    cfg.slack = static_cast<unsigned char>(std::clamp(slack, 0, 252));
    return cfg;
  }

  static Key key_of(const nav_msgs::msg::Path & path)
  {
    const auto & a = path.poses.front().pose.position;
    const auto & b = path.poses.back().pose.position;
    return {path.poses.size(), rclcpp::Time(path.header.stamp), {a.x, a.y}, {b.x, b.y}};
  }

  bool same_traverse(const nav_msgs::msg::Path & path) const
  {
    if (!key_) {
      return false;
    }
    const Key k = key_of(path);
    return k.size == key_->size && k.stamp == key_->stamp &&
           k.first.x == key_->first.x && k.first.y == key_->first.y &&
           k.last.x == key_->last.x && k.last.y == key_->last.y;
  }

  static std::shared_ptr<nav2_costmap_2d::Costmap2D> to_costmap(const nav2_msgs::msg::Costmap & m)
  {
    auto c = std::make_shared<nav2_costmap_2d::Costmap2D>(
      m.metadata.size_x, m.metadata.size_y, m.metadata.resolution,
      m.metadata.origin.position.x, m.metadata.origin.position.y);
    unsigned char * cells = c->getCharMap();
    const std::size_t n = std::min<std::size_t>(
      m.data.size(), static_cast<std::size_t>(m.metadata.size_x) * m.metadata.size_y);
    std::copy(m.data.begin(), m.data.begin() + static_cast<std::ptrdiff_t>(n), cells);
    return c;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  nav2_msgs::msg::Costmap::SharedPtr costmap_msg_;
  nav2_msgs::msg::Costmap::SharedPtr costmap_used_;
  std::chrono::steady_clock::time_point costmap_received_{};
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_;
  std::optional<Key> key_;
  std::vector<unsigned char> drawn_;
  std::string base_ = "base_footprint";
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr keep_out_pub_;
  std::mutex outline_mutex_;
  std::vector<Point> outline_;
  std::optional<Misfit> last_misfit_;
  std::optional<std::chrono::steady_clock::time_point> hold_since_;
  bool hold_set_ = false;
};

// traverse_for_goal_decorator.cpp (one library, one BT_REGISTER_NODES)
void register_traverse_for_goal(BT::BehaviorTreeFactory & factory);

}  // namespace rover_traverse

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<rover_traverse::IsTraverseClear>("IsTraverseClear");
  rover_traverse::register_traverse_for_goal(factory);
}
