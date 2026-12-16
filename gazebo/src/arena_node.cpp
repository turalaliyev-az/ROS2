// Sends the rover through the arena (worlds/arena.sdf) goal by goal. The rover finds its way with its own
// software only: lidar, depth camera, SLAM, Nav2, motor_bridge and the two firmwares. Whether it did well is
// judged by what really happened in Gazebo: its true place, what it touched, how near it passed.
//   params  names, notes, x, y, yaw; fault, fault_after (a fault of the drive on the way, "" = none, and after
//           how many metres); speed, timeout, repeat   (config/arena.yaml)
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/msg/collision_monitor_state.hpp>
#include <nav2_msgs/msg/speed_limit.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros_gz_interfaces/msg/float32_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "panel.hpp"

namespace hover
{
using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
constexpr int kPanelWidth = 992, kPanelHeight = 430;     // the image RViz shows

std::string num(double v, int digits) {char b[32]; std::snprintf(b, sizeof(b), "%.*f", digits, v); return b;}
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

struct Goal {std::string name, note, fault; double x, y, yaw, fault_after;};
struct Live
{
  double t = 0, set[2] = {}, v[2] = {}, battery = 0;
  int fault = 0, wheel = 0, recoveries = 0;
  bool ready = false, held = false;                      // held: the collision monitor's stop zone
  double x = 0, y = 0, z = 0, yaw = 0;                   // the true pose
  double way = 0, near = 9, nearest = 9;                 // since the goal was given
  std::vector<std::string> touched;
};

class Arena : public rclcpp::Node
{
public:
  Arena()
  : Node("hover_arena"), buffer_(get_clock()), listener_(buffer_)
  {
    const auto names = declare_parameter("names", std::vector<std::string>{});
    const auto notes = declare_parameter("notes", std::vector<std::string>{});
    const auto x = declare_parameter("x", std::vector<double>{}), y = declare_parameter("y", std::vector<double>{}),
      yaw = declare_parameter("yaw", std::vector<double>{}), after = declare_parameter("fault_after", std::vector<double>{});
    const auto fault = declare_parameter("fault", std::vector<std::string>{});
    speed_ = declare_parameter("speed", 0.5);
    timeout_ = declare_parameter("timeout", 150.0);
    repeat_ = declare_parameter("repeat", true);
    const size_t n = names.size();
    if (n == 0 || notes.size() != n || x.size() != n || y.size() != n || yaw.size() != n || fault.size() != n || after.size() != n) {
      throw std::runtime_error("arena: names, notes, x, y, yaw, fault and fault_after must be equally long");
    }
    for (size_t i = 0; i < n; i++) {
      goals_.push_back({names[i], notes[i], fault[i], x[i], y[i], yaw[i], after[i]});
      panel_.results.push_back({names[i], "", 0});
    }
    panel_.count = int(n);
    panel_.title = "Robot işə düşür";
    panel_.action = "Lidar, dərinlik kamerası, xəritə və naviqasiya gözlənilir";

    nav_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    inject_pub_ = create_publisher<std_msgs::msg::String>("hover/inject", 10);
    speed_pub_ = create_publisher<nav2_msgs::msg::SpeedLimit>("speed_limit", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("arena/markers", 10);
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("hover/panel", 2);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("arena/driven", 2);
    for (const char * topic : {"perception/people_cloud", "perception/people_obstacles", "perception/people_clearing"}) {
      people_pub_.push_back(create_publisher<sensor_msgs::msg::PointCloud2>(topic, 10));
    }
    controller_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "controller_server");

    using ros_gz_interfaces::msg::Float32Array;
    state_sub_ = create_subscription<Float32Array>("hover/state", 50, [this](Float32Array::ConstSharedPtr m) {on_state(m->data);});
    near_sub_ = create_subscription<Float32Array>("hover/near", 10, [this](Float32Array::ConstSharedPtr m) {
          if (m->data.size() < 2) {return;}
          const std::lock_guard<std::mutex> g(mutex_);
          live_.near = m->data[1];
          live_.nearest = std::min(live_.nearest, live_.near);
        });
    touch_sub_ = create_subscription<std_msgs::msg::String>("hover/touch", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
          RCLCPP_WARN(get_logger(), "TOUCHED: %s", m->data.c_str());
          const std::lock_guard<std::mutex> g(mutex_);
          live_.touched.push_back(m->data);
          panel_.events.push_back({live_.t, "toxundu"});
        });
    real_sub_ = create_subscription<nav_msgs::msg::Odometry>("hover/real_pose", 50,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_real(*m);});
    monitor_sub_ = create_subscription<nav2_msgs::msg::CollisionMonitorState>("collision_monitor_state", 10,
        [this](nav2_msgs::msg::CollisionMonitorState::ConstSharedPtr m) {
          const std::lock_guard<std::mutex> g(mutex_);
          live_.held = m->action_type == nav2_msgs::msg::CollisionMonitorState::STOP;
        });
    using namespace std::chrono_literals;
    show_timer_ = create_wall_timer(100ms, [this] {show();});
    worker_ = std::thread([this] {work();});
  }
  ~Arena() override {stop_ = true; if (worker_.joinable()) {worker_.join();}}

private:
  struct Stopped : std::exception {};

  // ======================== what comes in
  void on_state(const std::vector<float> & d)
  {
    if (d.size() < 20) {return;}
    const std::lock_guard<std::mutex> g(mutex_);
    live_.t = d[0];
    live_.set[0] = d[1]; live_.set[1] = d[2];
    live_.v[0] = d[3]; live_.v[1] = d[4];
    if (int(d[7]) != live_.fault) {
      panel_.events.push_back({live_.t, d[7] > 0 ? "xəta" : "xəta silindi"});
    }
    live_.fault = int(d[7]); live_.wheel = int(d[8]); live_.ready = d[9] > 0.5f;
    live_.battery = d[10];
    if (panel_.samples.empty() || live_.t - panel_.samples.back().t > 0.035) {
      panel_.samples.push_back({live_.t, (live_.set[0] + live_.set[1]) / 2, live_.v[0], live_.v[1]});
      while (panel_.samples.size() > 400) {panel_.samples.pop_front();}
    }
  }
  void on_real(const nav_msgs::msg::Odometry & m)
  {
    const auto & p = m.pose.pose;
    const std::lock_guard<std::mutex> g(mutex_);
    if (have_real_) {live_.way += std::hypot(p.position.x - live_.x, p.position.y - live_.y);}
    have_real_ = true;
    live_.x = p.position.x; live_.y = p.position.y; live_.z = p.position.z; live_.yaw = yaw_of(p.orientation);
    if (path_.poses.empty() || std::hypot(path_.poses.back().pose.position.x - live_.x,
      path_.poses.back().pose.position.y - live_.y) > 0.03)
    {
      geometry_msgs::msg::PoseStamped s;
      s.header.frame_id = "map";
      s.pose.position.x = live_.x; s.pose.position.y = live_.y; s.pose.position.z = 0.03;
      s.pose.orientation.w = 1;
      path_.poses.push_back(s);
    }
  }

  // ======================== the round
  Live live() {const std::lock_guard<std::mutex> g(mutex_); return live_;}
  void tick()
  {
    if (stop_ || !rclcpp::ok()) {throw Stopped();}
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  void pause(double s) {const double until = live().t + s; while (live().t < until) {tick();}}
  void inject(const std::string & s) {std_msgs::msg::String m; m.data = s; inject_pub_->publish(m);}
  void note(const std::string & s) {const std::lock_guard<std::mutex> g(mutex_); panel_.outcome = s;}

  // how far the rover's own idea of its place (SLAM) is from the truth; -1: it has none
  double place_error()
  {
    try {
      const auto t = buffer_.lookupTransform("map", "base_footprint", tf2::TimePointZero).transform.translation;
      const Live l = live();
      return std::hypot(t.x - l.x, t.y - l.y);
    } catch (const tf2::TransformException &) {
      return -1;
    }
  }

  // Nav2's answer: 1 there, 0 gave up, -1 out of time
  int drive(const Goal & goal)
  {
    Navigate::Goal g;
    g.pose.header.frame_id = "map";
    g.pose.pose.position.x = goal.x;
    g.pose.pose.position.y = goal.y;
    g.pose.pose.orientation.z = std::sin(goal.yaw / 2);
    g.pose.pose.orientation.w = std::cos(goal.yaw / 2);
    auto result = std::make_shared<std::atomic<int>>(2);   // 2 under way, 3 refused
    auto handle = std::make_shared<GoalHandle::SharedPtr>();
    auto handle_set = std::make_shared<std::atomic<bool>>(false);
    rclcpp_action::Client<Navigate>::SendGoalOptions o;
    o.goal_response_callback = [result, handle, handle_set](GoalHandle::SharedPtr h) {
        if (!h) {*result = 3;} else {*handle = h; *handle_set = true;}
      };
    o.feedback_callback = [this](GoalHandle::SharedPtr, const std::shared_ptr<const Navigate::Feedback> f) {
        const std::lock_guard<std::mutex> guard(mutex_);
        live_.recoveries = f->number_of_recoveries;
      };
    o.result_callback = [result](const GoalHandle::WrappedResult & r) {
        *result = r.code == rclcpp_action::ResultCode::SUCCEEDED ? 1 : 0;
      };
    for (int tries = 0; tries < 60; tries++) {             // Nav2 refuses goals until it is active
      *result = 2;
      g.pose.header.stamp = now();
      nav_->async_send_goal(g, o);
      while (*result == 2 && !*handle_set) {tick();}
      if (*result != 3) {break;}
      pause(2);
    }
    bool fault_made = goal.fault.empty();
    const double until = live().t + timeout_;
    while (*result == 2) {
      tick();
      const Live l = live();
      if (!fault_made && l.way > goal.fault_after) {
        fault_made = true;
        inject(goal.fault);
        const std::lock_guard<std::mutex> guard(mutex_);
        panel_.events.push_back({l.t, "qida kəsildi"});
      }
      if (l.t > until || l.z < -0.06) {
        nav_->async_cancel_goal(*handle);
        const double limit = live().t + 5;
        while (*result == 2 && live().t < limit) {tick();}
        return -1;
      }
    }
    return *result == 1 ? 1 : 0;
  }

  void work()
  {
    try {
      while (!have_real_ || !live().ready || !nav_->action_server_is_ready() || place_error() < 0) {tick();}
      pause(6);                                            // the first map
      for (int round = 1; round == 1 || repeat_; round++) {
        {const std::lock_guard<std::mutex> g(mutex_); for (auto & r : panel_.results) {r.value.clear(); r.state = 0;}}
        int passed = 0;
        double nearest = 9, way = 0, worst_place = 0;
        size_t touches = 0;
        for (size_t i = 0; i < goals_.size(); i++) {
          const Goal & goal = goals_[i];
          {
            const std::lock_guard<std::mutex> g(mutex_);
            panel_.number = int(i) + 1;
            panel_.title = goal.name; panel_.action = goal.note; panel_.outcome.clear();
            panel_.results[i].state = 1;
            panel_.events.clear();
            path_.poses.clear();
            live_.way = 0; live_.nearest = live_.near; live_.recoveries = 0; live_.touched.clear();
            current_ = int(i);
          }
          const double began = live().t;
          const int answer = drive(goal);
          const double took = live().t - began;
          pause(1.0);
          const Live l = live();
          const double off = std::hypot(l.x - goal.x, l.y - goal.y), place = place_error();
          const bool ok = answer == 1 && off < 0.4 && l.touched.empty() && l.z > -0.03 && l.fault == 0;
          std::string text = answer == 1 ? num(took, 0) + " saniyəyə çatdı, " + num(l.way, 1) + " m yol" :
            (l.z < -0.06 ? "Çuxura düşdü" : (answer == 0 ? "Yol tapmadı" : "Vaxt bitdi"));
          text += ", ən yaxın maneə " + num(l.nearest * 100, 0) + " sm";
          if (!l.touched.empty()) {text += ", TOXUNDU: " + l.touched.front();}
          if (l.recoveries) {text += ", " + std::to_string(l.recoveries) + " dəfə geri çəkildi";}
          {
            const std::lock_guard<std::mutex> g(mutex_);
            panel_.outcome = text;
            panel_.results[i].value = num(took, 0) + " s · " + num(l.nearest * 100, 0) + " sm";
            panel_.results[i].state = ok ? 2 : 3;
          }
          RCLCPP_INFO(get_logger(), "%s %zu. %s: %s; %.2f m from the goal, its own place wrong by %.1f cm", ok ? "PASS" : "FAIL",
            i + 1, goal.name.c_str(), text.c_str(), off, place * 100);
          passed += ok;
          nearest = std::min(nearest, l.nearest); way += l.way; touches += l.touched.size();
          worst_place = std::max(worst_place, place);
          pause(3.0);
          if (l.z < -0.06) {RCLCPP_ERROR(get_logger(), "the rover fell into the pit: the round ends"); return;}
        }
        {
          const std::lock_guard<std::mutex> g(mutex_);
          current_ = -1;
          panel_.title = std::to_string(passed) + " / " + std::to_string(goals_.size()) + " hədəfə çatdı, " +
            (touches ? std::to_string(touches) + " toxunma" : "heç nəyə toxunmadı");
          panel_.action = num(way, 0) + " m yol, ən yaxın maneə " + num(nearest * 100, 0) + " sm, mövqe səhvi ən çox " +
            num(worst_place * 100, 0) + " sm";
          panel_.outcome = repeat_ ? "Bir azdan yenidən başlayacaq" : "";
        }
        RCLCPP_INFO(get_logger(), "round %d: %d of %zu reached, %zu touches, %.0f m, nearest %.0f cm, worst place error %.1f cm",
          round, passed, goals_.size(), touches, way, nearest * 100, worst_place * 100);
        pause(12);
      }
    } catch (const Stopped &) {
    }
  }

  // ======================== what goes out
  visualization_msgs::msg::Marker marker(const char * ns, int id, int type, double x, double y, double z, float r, float g, float b)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "map";
    m.ns = ns; m.id = id; m.type = type;
    m.pose.position.x = x; m.pose.position.y = y; m.pose.position.z = z;
    m.pose.orientation.w = 1;
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1;
    return m;
  }

  void show()
  {
    // The robot's people detector does not run here (there are no people); the collision monitor stops the
    // robot when its cloud stays away, so it gets the empty one the detector sends without people.
    sensor_msgs::msg::PointCloud2 none;
    none.header.stamp = now();
    none.height = 1;
    for (const char * name : {"x", "y", "z"}) {
      sensor_msgs::msg::PointField f;
      f.name = name; f.offset = uint32_t(none.fields.size() * 4); f.datatype = f.FLOAT32; f.count = 1;
      none.fields.push_back(f);
    }
    none.point_step = 12; none.is_dense = true;
    for (size_t i = 0; i < people_pub_.size(); i++) {
      none.header.frame_id = i == 0 ? "odom" : "base_footprint";
      people_pub_[i]->publish(none);
    }
    // What the web panel does on the robot: the speed on its slider, and the turn radius that goes with it
    if (shown_++ % 10 == 0) {
      nav2_msgs::msg::SpeedLimit s;
      s.header.stamp = now();
      s.percentage = false;
      s.speed_limit = speed_;
      speed_pub_->publish(s);
      if (!radius_set_ && controller_->service_is_ready()) {
        radius_set_ = true;
        controller_->set_parameters({rclcpp::Parameter("FollowPath.regulated_linear_scaling_min_radius",
            std::max(0.5, speed_ * speed_ / 0.6))},
          [this](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
            if (f.get().empty() || !f.get()[0].successful) {radius_set_ = false;}
          });
      }
    }

    PanelData d;
    nav_msgs::msg::Path path;
    int current;
    {
      const std::lock_guard<std::mutex> g(mutex_);
      const Live & l = live_;
      panel_.now = l.t; panel_.battery = l.battery;
      const bool moves = std::fabs(l.v[0]) + std::fabs(l.v[1]) > 0.04;
      panel_.lamp = l.fault ? 2 : (l.ready ? 1 : 0);
      panel_.status = l.fault ? "Dayandırıldı: " + fault_text(l.fault, l.wheel) :
        (!l.ready ? "Lövhə hazır deyil" : (l.held ? "Qabaqda maneə: dayanma zonası saxladı" : (moves ? "Sürür" : "Durur")));
      if (l.near < 9) {panel_.status += " · yaxın maneə " + num(l.near, 2) + " m";}
      d = panel_;
      path = path_;
      current = current_;
    }
    sensor_msgs::msg::Image img;
    img.header.stamp = now();
    img.header.frame_id = "map";
    img.width = kPanelWidth; img.height = kPanelHeight; img.step = kPanelWidth * 3;
    img.encoding = "rgb8";
    img.data = panel_draw(d, kPanelWidth, kPanelHeight);
    image_pub_->publish(std::move(img));
    path.header.frame_id = "map";
    path_pub_->publish(path);

    using M = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray a;
    for (size_t i = 0; i < goals_.size(); i++) {
      const int state = d.results[i].state;
      auto disc = marker("goal", int(i), M::CYLINDER, goals_[i].x, goals_[i].y, 0.02,
          state == 2 ? 0.04f : (state == 3 ? 0.86f : (int(i) == current ? 0.98f : 0.45f)),
          state == 2 ? 0.67f : (state == 3 ? 0.24f : (int(i) == current ? 0.7f : 0.45f)),
          state == 2 ? 0.14f : (state == 3 ? 0.24f : (int(i) == current ? 0.08f : 0.5f)));
      disc.scale.x = disc.scale.y = 0.36; disc.scale.z = 0.03;
      a.markers.push_back(disc);
      auto label = marker("number", int(i), M::TEXT_VIEW_FACING, goals_[i].x, goals_[i].y, 1.0, 1, 1, 1);
      label.scale.z = 0.34; label.text = std::to_string(i + 1);
      a.markers.push_back(label);
    }
    marker_pub_->publish(a);
  }

  std::vector<Goal> goals_;
  double speed_ = 0.5, timeout_ = 150;
  bool repeat_ = true, radius_set_ = false;
  std::mutex mutex_;
  Live live_;
  PanelData panel_;
  nav_msgs::msg::Path path_;
  int current_ = -1;
  uint64_t shown_ = 0;
  std::atomic<bool> have_real_{false}, stop_{false};
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp_action::Client<Navigate>::SharedPtr nav_;
  std::shared_ptr<rclcpp::AsyncParametersClient> controller_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr inject_pub_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> people_pub_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Float32Array>::SharedPtr state_sub_, near_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr touch_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr real_sub_;
  rclcpp::Subscription<nav2_msgs::msg::CollisionMonitorState>::SharedPtr monitor_sub_;
  rclcpp::TimerBase::SharedPtr show_timer_;
  std::thread worker_;
};
}  // namespace hover

int main(int argc, char ** argv)
{
  hover::panel_init(argc, argv);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hover::Arena>());
  rclcpp::shutdown();
  return 0;
}
