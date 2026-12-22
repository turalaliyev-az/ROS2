// Unwedge: a Nav2 behavior_server plugin, the recovery for a robot stopped
// too near something to turn or drive on (rover_traverse/unwedge.hpp).
//
// It is called through the DriveOnHeading action, under its own name:
//   <DriveOnHeading server_name="unwedge" dist_to_travel="0.5" speed="0.08"
//                   time_allowance="20.0"/>
// dist_to_travel is how far it may drive either way, speed its speed (turns
// at turn_speed). It fails at once when the robot is not wedged (more than
// wedged_clearance from everything, or free to turn round), and when no
// move gives it more room; then the tree's other recoveries follow.
//
// The local costmap decides, not the sensors alone: it remembers what the
// camera saw ahead after it went out of sight, and below the lidar nothing
// else sees behind the robot. The velocity goes the way of every other
// behavior's (smoother, collision monitor, motion_guard).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

#include "rover_traverse/unwedge.hpp"

namespace rover_traverse
{

using DriveOnHeadingAction = nav2_msgs::action::DriveOnHeading;
using nav2_behaviors::ResultStatus;
using nav2_behaviors::Status;

namespace
{

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

}  // namespace

class Unwedge : public nav2_behaviors::TimedBehavior<DriveOnHeadingAction>
{
public:
  void onConfigure() override
  {
    auto node = node_.lock();
    const std::string p = behavior_name_ + ".";
    nav2_util::declare_parameter_if_not_declared(node, p + "wedged_clearance",
                                                 rclcpp::ParameterValue(0.10));
    nav2_util::declare_parameter_if_not_declared(node, p + "turn_speed",
                                                 rclcpp::ParameterValue(0.3));
    nav2_util::declare_parameter_if_not_declared(node, p + "max_moves", rclcpp::ParameterValue(3));
    nav2_util::declare_parameter_if_not_declared(node, p + "margin", rclcpp::ParameterValue(0.03));
    node->get_parameter(p + "wedged_clearance", wedged_clearance_);
    node->get_parameter(p + "turn_speed", turn_speed_);
    node->get_parameter(p + "max_moves", max_moves_);
    node->get_parameter(p + "margin", base_cfg_.margin);

    std::string costmap_topic = "local_costmap/costmap_raw";
    std::string footprint_topic = "local_costmap/published_footprint";
    if (node->has_parameter("local_costmap_topic")) {
      node->get_parameter("local_costmap_topic", costmap_topic);
    }
    if (node->has_parameter("local_footprint_topic")) {
      node->get_parameter("local_footprint_topic", footprint_topic);
    }
    // As Nav2's costmap publisher: latched, reliable.
    costmap_sub_ = node->create_subscription<nav2_msgs::msg::Costmap>(
      costmap_topic, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](nav2_msgs::msg::Costmap::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        costmap_ = std::move(m);
      });
    footprint_sub_ = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
      footprint_topic, rclcpp::SystemDefaultsQoS(),
      [this](geometry_msgs::msg::PolygonStamped::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        footprint_ = std::move(m);
      });
  }

  // Its own costmap subscription: none of the server's collision checkers.
  nav2_core::CostmapInfoType getResourceInfo() override {return nav2_core::CostmapInfoType::LOCAL;}

  void onCleanup() override
  {
    costmap_sub_.reset();
    footprint_sub_.reset();
  }

  ResultStatus onRun(const std::shared_ptr<const DriveOnHeadingAction::Goal> command) override
  {
    cfg_ = base_cfg_;
    cfg_.max_dist = std::clamp(std::abs(static_cast<double>(command->target.x)), 0.05, 1.0);
    speed_ = std::clamp(std::abs(static_cast<double>(command->speed)), 0.03, 0.15);
    allowance_ = rclcpp::Duration(command->time_allowance);
    if (allowance_.seconds() <= 0.0) {
      allowance_ = rclcpp::Duration::from_seconds(20.0);
    }
    started_ = clock_->now();
    moves_ = 0;

    Pose2D pose;
    if (!look(pose)) {
      return {Status::FAILED, DriveOnHeadingAction::Result::TF_ERROR};
    }
    first_clearance_ = outline_clearance(outline_, pose, obstacles_, cfg_.cell);
    const double room = turn_room(outline_, pose.x, pose.y, obstacles_, cfg_.cell);
    if (first_clearance_ >= wedged_clearance_ || room >= cfg_.margin) {
      RCLCPP_INFO(logger_, "Unwedge: not wedged (outline %.0f cm clear, %.0f cm to turn round)",
                  first_clearance_ * 100.0, room * 100.0);
      return {Status::FAILED, DriveOnHeadingAction::Result::INVALID_INPUT};
    }
    if (!next_move(pose)) {
      RCLCPP_WARN(logger_, "Unwedge: wedged (outline %.0f cm clear) and no move gives more room",
                  first_clearance_ * 100.0);
      return {Status::FAILED, DriveOnHeadingAction::Result::COLLISION_AHEAD};
    }
    return {Status::SUCCEEDED, DriveOnHeadingAction::Result::NONE};
  }

  ResultStatus onCycleUpdate() override
  {
    if (clock_->now() - started_ > allowance_) {
      stopRobot();
      RCLCPP_WARN(logger_, "Unwedge: out of time");
      return {Status::FAILED, DriveOnHeadingAction::Result::TIMEOUT};
    }
    Pose2D pose;
    if (!look(pose)) {
      stopRobot();
      return {Status::FAILED, DriveOnHeadingAction::Result::TF_ERROR};
    }
    const double sign = move_.amount >= 0.0 ? 1.0 : -1.0;
    const double done = move_.straight ?
      sign * ((pose.x - from_.x) * std::cos(from_.yaw) + (pose.y - from_.y) * std::sin(from_.yaw)) :
      sign * wrap(pose.yaw - from_.yaw);
    const double left = std::abs(move_.amount) - done;
    if (left <= (move_.straight ? 0.01 : 0.03)) {
      stopRobot();
      ++moves_;
      const double clear = outline_clearance(outline_, pose, obstacles_, cfg_.cell);
      const double room = turn_room(outline_, pose.x, pose.y, obstacles_, cfg_.cell);
      if (room >= cfg_.margin || clear >= wedged_clearance_) {
        RCLCPP_INFO(logger_, "Unwedge: out (outline %.0f cm clear, %.0f cm to turn round)",
                    clear * 100.0, room * 100.0);
        return {Status::SUCCEEDED, DriveOnHeadingAction::Result::NONE};
      }
      if (moves_ >= max_moves_ || !next_move(pose)) {
        return finish(clear);
      }
      return {Status::RUNNING, DriveOnHeadingAction::Result::NONE};
    }
    // Still clear a little further on? The costmap moves on (someone steps in).
    Move part = move_;
    part.amount = sign * std::min(std::abs(move_.amount), done + (move_.straight ? 0.04 : 0.13));
    if (outline_clearance(outline_, after(from_, part), obstacles_, cfg_.cell) < floor_ - 0.01) {
      stopRobot();
      RCLCPP_WARN(logger_, "Unwedge: something came in the way; stopped");
      return finish(outline_clearance(outline_, pose, obstacles_, cfg_.cell));
    }
    auto cmd = std::make_unique<geometry_msgs::msg::TwistStamped>();
    cmd->header.frame_id = robot_base_frame_;
    cmd->header.stamp = clock_->now();
    if (move_.straight) {
      cmd->twist.linear.x = sign * std::clamp(left * 1.5, 0.03, speed_);
    } else {
      cmd->twist.angular.z = sign * std::clamp(left * 1.5, 0.15, turn_speed_);
    }
    vel_pub_->publish(std::move(cmd));
    return {Status::RUNNING, DriveOnHeadingAction::Result::NONE};
  }

private:
  ResultStatus finish(double clear)
  {
    if (clear >= first_clearance_ + cfg_.gain) {
      RCLCPP_INFO(logger_, "Unwedge: more room (outline %.0f cm clear, was %.0f cm)",
                  clear * 100.0, first_clearance_ * 100.0);
      return {Status::SUCCEEDED, DriveOnHeadingAction::Result::NONE};
    }
    RCLCPP_WARN(logger_, "Unwedge: no more room (outline %.0f cm clear)", clear * 100.0);
    return {Status::FAILED, DriveOnHeadingAction::Result::COLLISION_AHEAD};
  }

  bool next_move(const Pose2D & pose)
  {
    const auto m = choose_move(outline_, pose, obstacles_, cfg_);
    if (!m) {
      return false;
    }
    move_ = *m;
    from_ = pose;
    floor_ = std::min(outline_clearance(outline_, pose, obstacles_, cfg_.cell), cfg_.margin);
    RCLCPP_INFO(logger_, "Unwedge: %s %.2f %s (outline %.0f cm clear; then %.0f cm room)",
                move_.straight ? (move_.amount > 0.0 ? "ahead" : "back") : "turn",
                move_.straight ? std::abs(move_.amount) : move_.amount * 180.0 / M_PI,
                move_.straight ? "m" : "deg",
                outline_clearance(outline_, pose, obstacles_, cfg_.cell) * 100.0,
                move_.room * 100.0);
    return true;
  }

  // The robot's pose, outline and the obstacles around it (costmap frame).
  bool look(Pose2D & pose)
  {
    nav2_msgs::msg::Costmap::SharedPtr costmap;
    geometry_msgs::msg::PolygonStamped::SharedPtr footprint;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      costmap = costmap_;
      footprint = footprint_;
    }
    if (!costmap || !footprint) {
      RCLCPP_WARN(logger_, "Unwedge: no local costmap or footprint yet");
      return false;
    }
    geometry_msgs::msg::PoseStamped robot;
    if (!nav2_util::getCurrentPose(robot, *tf_, costmap->header.frame_id, robot_base_frame_,
                                   transform_tolerance_))
    {
      return false;
    }
    pose = {robot.pose.position.x, robot.pose.position.y, yaw_of(robot.pose.orientation)};
    if (footprint != outline_from_ && take_outline(*footprint)) {
      outline_from_ = footprint;
    }
    obstacles_.clear();
    const auto & meta = costmap->metadata;
    const double res = meta.resolution;
    double reach = 0.0;
    for (const Point & q : outline_) {
      reach = std::max(reach, std::hypot(q.x, q.y));
    }
    const double radius = reach + cfg_.max_dist + 0.3;
    for (unsigned int j = 0; j < meta.size_y; ++j) {
      const double y = meta.origin.position.y + (j + 0.5) * res;
      if (std::abs(y - pose.y) > radius) {
        continue;
      }
      for (unsigned int i = 0; i < meta.size_x; ++i) {
        const std::size_t k = static_cast<std::size_t>(j) * meta.size_x + i;
        if (k >= costmap->data.size() || costmap->data[k] != nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        const double x = meta.origin.position.x + (i + 0.5) * res;
        if (std::hypot(x - pose.x, y - pose.y) <= radius) {
          obstacles_.push_back({x, y});
        }
      }
    }
    cfg_.cell = res;
    return outline_.size() >= 3;
  }

  // The published outline (costmap frame, where the robot stood) in the robot's frame.
  bool take_outline(const geometry_msgs::msg::PolygonStamped & msg)
  {
    if (msg.polygon.points.size() < 3) {
      return false;
    }
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_->lookupTransform(robot_base_frame_, msg.header.frame_id, msg.header.stamp,
                               rclcpp::Duration::from_seconds(0.2));
    } catch (const std::exception &) {
      return false;
    }
    const double yaw = yaw_of(t.transform.rotation);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    outline_.clear();
    for (const auto & q : msg.polygon.points) {
      outline_.push_back({c * q.x - s * q.y + t.transform.translation.x,
                          s * q.x + c * q.y + t.transform.translation.y});
    }
    return true;
  }

  UnwedgeConfig base_cfg_;
  UnwedgeConfig cfg_;
  double wedged_clearance_ = 0.10;
  double turn_speed_ = 0.3;
  int max_moves_ = 3;
  double speed_ = 0.08;
  rclcpp::Duration allowance_{0, 0};
  rclcpp::Time started_;
  int moves_ = 0;
  double first_clearance_ = 0.0;
  double floor_ = 0.0;
  Move move_;
  Pose2D from_;
  std::vector<Point> outline_;
  std::vector<Point> obstacles_;
  geometry_msgs::msg::PolygonStamped::SharedPtr outline_from_;
  std::mutex mutex_;
  nav2_msgs::msg::Costmap::SharedPtr costmap_;
  geometry_msgs::msg::PolygonStamped::SharedPtr footprint_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_sub_;
};

}  // namespace rover_traverse

PLUGINLIB_EXPORT_CLASS(rover_traverse::Unwedge, nav2_core::Behavior)
