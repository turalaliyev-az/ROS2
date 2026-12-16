// Course runner: drives the hall's course with the rover's own Nav2, goal by
// goal, and says for each whether the rover got there or found it could not
// (and what its depth camera reported there), against what is expected.
//
//   params   names, x, y, yaw, expect (bool: reachable), timeout (s per goal)
//   out      /course/markers   the goals in RViz, green when reached, red when not
//            /course/report    String, the table at the end
//
// A goal the rover cannot reach is not an error here: seeing that it cannot
// (a door too narrow, a curb, the platform's edge) is what the course tests.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace rover_gazebo
{

using Navigate = nav2_msgs::action::NavigateToPose;
using visualization_msgs::msg::Marker;

class CourseRunner : public rclcpp::Node
{
public:
  CourseRunner()
  : Node("course_runner")
  {
    names_ = declare_parameter("names", std::vector<std::string>{});
    x_ = declare_parameter("x", std::vector<double>{});
    y_ = declare_parameter("y", std::vector<double>{});
    yaw_ = declare_parameter("yaw", std::vector<double>{});
    expect_ = declare_parameter("expect", std::vector<bool>{});
    timeout_ = declare_parameter("timeout", 120.0);
    const size_t n = names_.size();
    if (x_.size() != n || y_.size() != n || yaw_.size() != n || expect_.size() != n) {
      throw std::runtime_error("course: names, x, y, yaw and expect must be equally long");
    }
    outcome_.assign(n, "");
    reached_.assign(n, false);
    tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
    nav_ = rclcpp_action::create_client<Navigate>(this, "/navigate_to_pose");
    markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("/course/markers",
        rclcpp::QoS(1).transient_local());
    report_pub_ = create_publisher<std_msgs::msg::String>("/course/report",
        rclcpp::QoS(1).transient_local());
    terrain_sub_ = create_subscription<std_msgs::msg::String>("/depth/terrain", 10,
        [this](std_msgs::msg::String::SharedPtr m) {terrain_ = m->data;});
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] {step();});
  }

private:
  void step()
  {
    publish_markers();
    if (busy_ || done_) {
      return;
    }
    if (!nav_->action_server_is_ready()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for Nav2");
      return;
    }
    if (!pose(rx_, ry_)) {
      return;
    }
    if (index_ >= names_.size()) {
      finish();
      return;
    }
    start(index_);
  }

  bool pose(double & x, double & y)
  {
    try {
      const auto t = tf_->lookupTransform("odom", "base_footprint", tf2::TimePointZero);
      x = t.transform.translation.x;
      y = t.transform.translation.y;
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void start(size_t i)
  {
    busy_ = true;
    started_ = now();
    Navigate::Goal goal;
    goal.pose.header.frame_id = "odom";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = x_[i];
    goal.pose.pose.position.y = y_[i];
    goal.pose.pose.orientation.z = std::sin(yaw_[i] / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw_[i] / 2.0);
    RCLCPP_INFO(get_logger(), "goal %zu/%zu: %s (%.2f, %.2f)%s", i + 1, names_.size(),
      names_[i].c_str(), x_[i], y_[i], expect_[i] ? "" : " - expected out of reach");
    rclcpp_action::Client<Navigate>::SendGoalOptions o;
    o.goal_response_callback = [this, i](rclcpp_action::ClientGoalHandle<Navigate>::SharedPtr g) {
        if (!g) {
          // Nav2 up but not yet active: the same goal again shortly.
          if (++refusals_ <= 60) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
              "Nav2 not ready for goals yet, trying again");
            retry_ = create_wall_timer(std::chrono::seconds(2), [this] {
                retry_->cancel();
                busy_ = false;
              });
            return;
          }
          end(i, "refused");
          return;
        }
        refusals_ = 0;
        goal_ = g;
        deadline_ = create_wall_timer(std::chrono::duration<double>(timeout_), [this, i] {
            deadline_->cancel();
            if (busy_ && index_ == i && goal_) {
              timed_out_ = true;
              nav_->async_cancel_goal(goal_);
            }
          });
      };
    o.result_callback = [this, i](const rclcpp_action::ClientGoalHandle<Navigate>::WrappedResult & r) {
        if (deadline_) {
          deadline_->cancel();
        }
        end(i, r.code == rclcpp_action::ResultCode::SUCCEEDED ? "reached" :
          timed_out_ ? "not reached (time out)" : "not reached");
      };
    timed_out_ = false;
    nav_->async_send_goal(goal, o);
  }

  void end(size_t i, const std::string & what)
  {
    double x = rx_, y = ry_;
    pose(x, y);
    const double off = std::hypot(x - x_[i], y - y_[i]);
    const double secs = (now() - started_).seconds();
    char line[256];
    std::snprintf(line, sizeof(line), "%s after %.0f s, stopped %.2f m from it", what.c_str(),
      secs, off);
    outcome_[i] = line;
    reached_[i] = what == "reached";
    RCLCPP_INFO(get_logger(), "  %s: %s%s", names_[i].c_str(), line,
      reached_[i] == expect_[i] ? "  (as expected)" : "  (NOT as expected)");
    RCLCPP_INFO(get_logger(), "  depth camera: %s", terrain_.substr(0, 400).c_str());
    goal_.reset();
    busy_ = false;
    ++index_;
  }

  void finish()
  {
    done_ = true;
    std::string text = "Course:\n";
    int good = 0;
    for (size_t i = 0; i < names_.size(); ++i) {
      const bool ok = reached_[i] == expect_[i];
      good += ok ? 1 : 0;
      text += "  " + std::string(ok ? "OK  " : "FAIL") + "  " + names_[i] + ": " + outcome_[i] +
        (expect_[i] ? "" : " (expected out of reach)") + "\n";
    }
    text += "  " + std::to_string(good) + " of " + std::to_string(names_.size()) + " as expected\n";
    RCLCPP_INFO(get_logger(), "\n%s", text.c_str());
    std_msgs::msg::String m;
    m.data = text;
    report_pub_->publish(m);
  }

  void publish_markers()
  {
    visualization_msgs::msg::MarkerArray arr;
    for (size_t i = 0; i < names_.size(); ++i) {
      Marker disc;
      disc.header.frame_id = "odom";
      disc.header.stamp = now();
      disc.ns = "goals";
      disc.id = static_cast<int>(2 * i);
      disc.type = Marker::CYLINDER;
      disc.pose.position.x = x_[i];
      disc.pose.position.y = y_[i];
      disc.pose.position.z = 0.01;
      disc.pose.orientation.w = 1.0;
      disc.scale.x = disc.scale.y = 0.3;
      disc.scale.z = 0.02;
      const bool tried = i < reached_.size() && !outcome_[i].empty();
      disc.color.a = 0.8f;
      disc.color.r = tried && !reached_[i] ? 0.9f : 0.2f;
      disc.color.g = tried && reached_[i] ? 0.85f : (tried ? 0.2f : 0.6f);
      disc.color.b = tried ? 0.2f : 0.95f;
      arr.markers.push_back(disc);
      Marker label = disc;
      label.id = static_cast<int>(2 * i + 1);
      label.type = Marker::TEXT_VIEW_FACING;
      label.pose.position.z = 0.6;
      label.scale.z = 0.18;
      label.color.r = label.color.g = label.color.b = 1.0f;
      label.text = std::to_string(i + 1) + ". " + names_[i];
      arr.markers.push_back(label);
    }
    markers_->publish(arr);
  }

  std::vector<std::string> names_;
  std::vector<double> x_, y_, yaw_;
  std::vector<bool> expect_, reached_;
  std::vector<std::string> outcome_;
  double timeout_ = 120.0;
  size_t index_ = 0;
  bool busy_ = false, done_ = false, timed_out_ = false;
  double rx_ = 0.0, ry_ = 0.0;
  rclcpp::Time started_;
  std::string terrain_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp_action::Client<Navigate>::SharedPtr nav_;
  rclcpp_action::ClientGoalHandle<Navigate>::SharedPtr goal_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr report_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr terrain_sub_;
  rclcpp::TimerBase::SharedPtr timer_, deadline_, retry_;
  int refusals_ = 0;
};

}  // namespace rover_gazebo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_gazebo::CourseRunner>());
  rclcpp::shutdown();
  return 0;
}
