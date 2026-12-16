// Front stop gate: owns the collision monitor's FrontStop zone. Switches it on
// only while the robot is commanded forward, and shapes it to the arc the
// robot is commanded on (front_stop.hpp says why for both).
//
//   in    cmd_vel_smoothed (Twist): what goes into the collision monitor
//         /front_stop/hold (Bool, latched): true asks for the zone off
//         (rover_warehouse while docking in the I/O bay)
//   out   /collision_monitor parameter FrontStop.enabled
//         /front_stop/polygon (PolygonStamped, latched, base_footprint):
//         the zone, for the monitor's FrontStop.polygon_sub_topic
//
// Parameters: footprint (Nav2's string, required: rover_bringup's profile
// passes the robot's), length (how far ahead of the nose), margin.
//
// The monitor has no zone at all until it has a shape from here, and it
// subscribes best effort: the latched copy never reaches it, and a message
// sent just as it turns up can be lost (2026-12-10: in mapping mode it never
// got one while the robot drove straight). So the shape goes out on every
// change, once a second for 5 s whenever the subscribers change, and every
// `keepalive` seconds besides (not faster: the monitor logs each one).
// A changed command switches the zone at once; once a second the wanted state
// is set again, since a restarted collision monitor comes back with the zone on.

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_depth/front_stop.hpp"
#include "std_msgs/msg/bool.hpp"

namespace rover_depth
{

class FrontStopGate : public rclcpp::Node
{
public:
  FrontStopGate()
  : Node("front_stop_gate"),
    zone_(make_zone())
  {
    polygon_ = declare_parameter("polygon", std::string("FrontStop"));
    frame_ = declare_parameter("frame", std::string("base_footprint"));
    rule_.reverse = declare_parameter("reverse_speed", rule_.reverse);
    rule_.turning = declare_parameter("turn_rate", rule_.turning);
    monitor_ = std::make_shared<rclcpp::AsyncParametersClient>(this,
        declare_parameter("collision_monitor", std::string("/collision_monitor")));
    shape_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>(
      declare_parameter("polygon_topic", std::string("/front_stop/polygon")),
      rclcpp::QoS(1).transient_local().reliable());
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      declare_parameter("cmd_topic", std::string("cmd_vel_smoothed")), 10,
      [this](geometry_msgs::msg::Twist::SharedPtr m) {
        v_ = m->linear.x;
        w_ = m->angular.z;
        reshape(false);
        apply(false);
      });
    hold_sub_ = create_subscription<std_msgs::msg::Bool>("/front_stop/hold",
        rclcpp::QoS(1).transient_local().reliable(),
        [this](std_msgs::msg::Bool::SharedPtr m) {
          held_ = m->data;
          apply(false);
        });
    keepalive_ = declare_parameter("keepalive", 10);
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
          const std::size_t subscribers = shape_pub_->get_subscription_count();
          if (subscribers != subscribers_) {
            burst_ = 5;
            subscribers_ = subscribers;
          }
          if (burst_ > 0) {
            --burst_;
            reshape(true);
          } else if (++quiet_ >= keepalive_) {
            reshape(true);
          }
          apply(true);
        });
    RCLCPP_INFO(get_logger(), "%s: %.2f m ahead of the nose (%.3f m), %.3f m to each side",
      polygon_.c_str(), length_, zone_.nose(), zone_.side());
    reshape(true);
  }

private:
  FrontZone make_zone()
  {
    const std::string footprint = declare_parameter("footprint", std::string(""));
    if (footprint.empty()) {
      // Without it the monitor would have no front stop zone at all.
      throw std::invalid_argument("front_stop_gate: the footprint parameter is required");
    }
    length_ = declare_parameter("length", 0.30);
    return FrontZone(parse_footprint(footprint), length_,
             declare_parameter("margin", 0.05), declare_parameter("max_radius", 3.0),
             declare_parameter("radius_step", 1.25));
  }

  void reshape(bool again)
  {
    Shape shape = zone_.shape(v_, w_);
    if (!again && same(shape, sent_shape_)) {
      return;
    }
    geometry_msgs::msg::PolygonStamped msg;
    msg.header.frame_id = frame_;
    msg.header.stamp = now();
    for (const Point2 & p : shape) {
      geometry_msgs::msg::Point32 q;
      q.x = static_cast<float>(p.x);
      q.y = static_cast<float>(p.y);
      msg.polygon.points.push_back(q);
    }
    shape_pub_->publish(msg);
    sent_shape_ = std::move(shape);
    quiet_ = 0;
  }

  // Within 2 mm everywhere: not worth sending again.
  static bool same(const Shape & a, const Shape & b)
  {
    if (a.size() != b.size()) {
      return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
      if (std::hypot(a[i].x - b[i].x, a[i].y - b[i].y) > 0.002) {
        return false;
      }
    }
    return true;
  }

  void apply(bool again)
  {
    const bool on = rule_.on(v_, w_, held_);
    if (!monitor_->service_is_ready()) {
      sent_.reset();   // set it once the monitor is (back) up
      return;
    }
    if (sent_ && *sent_ == on && !again) {
      return;
    }
    if (!sent_ || *sent_ != on) {
      RCLCPP_INFO(get_logger(), "%s: %s", polygon_.c_str(), on ? "on" :
        held_ ? "off (held: docking)" : "off (reversing or turning on the spot)");
    }
    sent_ = on;
    monitor_->set_parameters({rclcpp::Parameter(polygon_ + ".enabled", on)});
  }

  double length_ = 0.30;
  FrontZone zone_;
  std::string polygon_, frame_;
  FrontStopRule rule_;
  double v_ = 0.0, w_ = 0.0;
  bool held_ = false;
  std::optional<bool> sent_;
  Shape sent_shape_;
  std::size_t subscribers_ = 0;
  int burst_ = 0, quiet_ = 0;   // shapes still to send once a second; seconds since the last
  int64_t keepalive_ = 10;
  rclcpp::AsyncParametersClient::SharedPtr monitor_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr shape_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hold_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_depth

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_depth::FrontStopGate>());
  rclcpp::shutdown();
  return 0;
}
