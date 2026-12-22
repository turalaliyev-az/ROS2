// TraverseForGoal: a BT decorator around FollowPath that ticks it only while
// the traverse in {path} was drawn for the goal in {goal}.
//
//   <TraverseForGoal path="{path}" goal="{goal}">
//     <FollowPath path="{path}" .../>
//   </TraverseForGoal>
//
// A new goal while a trip runs (preemption) is drawn a traverse at the next
// planning tick, up to a second later, and until then FollowPath kept the
// old one. A robot standing at the old traverse's end "arrived" at once: on
// 2026-12-22 09:35:09 a goal 2.5 m away was reported reached 0.6 s after it
// was sent, no traverse ever drawn for it. In between the robot now stands
// (FollowPath halted) and the decorator is RUNNING, which keeps the
// PipelineSequence from finishing.
//
// The goal a traverse was drawn for is the one on the blackboard when the
// traverse first shows up here (ComputePathToPose plans for {goal}).
//
// It also holds the robot while {hold} (IsTraverseClear: the robot's outline
// doesn't fit along the traverse a little ahead, and a traverse another way
// is being drawn): driving on, the robot reached the very place it doesn't
// fit before the new traverse came (simulated changed hall, 2026-12-22).
#include <cmath>
#include <optional>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/decorator_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rover_traverse
{

class TraverseForGoal : public BT::DecoratorNode
{
public:
  TraverseForGoal(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::DecoratorNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "The traverse FollowPath follows"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "The goal navigated to"),
      BT::InputPort<bool>("hold", false, "Stand until a traverse the robot fits along comes"),
    };
  }

private:
  struct Key
  {
    std::size_t size = 0;
    int32_t sec = 0;
    uint32_t nanosec = 0;
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
    bool operator==(const Key & o) const
    {
      return size == o.size && sec == o.sec && nanosec == o.nanosec && x0 == o.x0 &&
             y0 == o.y0 && x1 == o.x1 && y1 == o.y1;
    }
  };

  static Key key_of(const nav_msgs::msg::Path & p)
  {
    Key k;
    k.size = p.poses.size();
    k.sec = p.header.stamp.sec;
    k.nanosec = p.header.stamp.nanosec;
    if (!p.poses.empty()) {
      k.x0 = p.poses.front().pose.position.x;
      k.y0 = p.poses.front().pose.position.y;
      k.x1 = p.poses.back().pose.position.x;
      k.y1 = p.poses.back().pose.position.y;
    }
    return k;
  }

  // The same goal: position and heading (a goal sent again has a new stamp).
  static bool same_goal(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
  {
    return std::hypot(a.position.x - b.position.x, a.position.y - b.position.y) < 1e-3 &&
           std::abs(a.orientation.z - b.orientation.z) < 1e-4 &&
           std::abs(a.orientation.w - b.orientation.w) < 1e-4;
  }

  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    geometry_msgs::msg::PoseStamped goal;
    if (!getInput("path", path) || !getInput("goal", goal)) {
      return child_node_->executeTick();   // nothing to judge by: as before
    }
    const Key k = key_of(path);
    if (!key_ || !(k == *key_)) {
      key_ = k;
      drawn_for_ = goal.pose;
    }
    bool hold = false;
    getInput("hold", hold);
    const bool new_goal = !same_goal(goal.pose, *drawn_for_);
    if (new_goal || hold) {
      if (child_node_->status() == BT::NodeStatus::RUNNING) {
        RCLCPP_INFO(node_->get_logger(), new_goal ? "New goal: the robot waits for its traverse" :
                    "The robot waits for a traverse it fits along");
        haltChild();
      }
      setStatus(BT::NodeStatus::RUNNING);
      return BT::NodeStatus::RUNNING;
    }
    return child_node_->executeTick();
  }

  rclcpp::Node::SharedPtr node_;
  std::optional<Key> key_;
  std::optional<geometry_msgs::msg::Pose> drawn_for_;
};

void register_traverse_for_goal(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<TraverseForGoal>("TraverseForGoal");
}

}  // namespace rover_traverse
