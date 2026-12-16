// Drives the simulated rover through the fault tests of the hoverboard drive and shows them in RViz.
// Speeds go out on /cmd_vel to the robot's real motor_bridge; the faults are made in the Gazebo
// plugin (/hover/inject); what is measured is the robot's true motion in Gazebo.
#include <tf2_ros/transform_broadcaster.h>

#include <atomic>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/msg/float32_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "panel.hpp"

namespace hover
{
using std::placeholders::_1;

double wrap(double a) {return std::remainder(a, 2 * M_PI);}
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
constexpr int kPanelWidth = 920, kPanelHeight = 520;  // the image RViz shows
std::string num(double v, int digits) {char b[32]; std::snprintf(b, sizeof(b), "%.*f", digits, v); return b;}

struct Pose {double x = 0, y = 0, yaw = 0;};
struct Live                                            // the newest of everything
{
  double t = 0, set[2] = {}, v[2] = {}, battery = 0, push = 0;
  int fault = 0, wheel = 0;
  bool ready = false;
  Pose real, odom;
  std::string bridge_fault;                            // what motor_bridge tells the panel of the robot
};

class Scenarios : public rclcpp::Node
{
public:
  Scenarios()
  : Node("hover_scenarios"), tf_(this)
  {
    repeat_ = declare_parameter("repeat", true);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    inject_pub_ = create_publisher<std_msgs::msg::String>("hover/inject", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("hover/markers", 10);
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("hover/panel", 2);
    real_pub_ = create_publisher<nav_msgs::msg::Path>("hover/path_real", 2);
    odom_pub_ = create_publisher<nav_msgs::msg::Path>("hover/path_odometry", 2);
    state_sub_ = create_subscription<ros_gz_interfaces::msg::Float32Array>("hover/state", 50,
        std::bind(&Scenarios::on_state, this, _1));
    real_sub_ = create_subscription<nav_msgs::msg::Odometry>("hover/real_pose", 50,
        std::bind(&Scenarios::on_real, this, _1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom", 50, std::bind(&Scenarios::on_odom, this, _1));
    fault_sub_ = create_subscription<std_msgs::msg::String>("drive/fault", rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr m) {
          const std::lock_guard<std::mutex> g(mutex_); live_.bridge_fault = m->data;
        });
    using namespace std::chrono_literals;
    control_timer_ = create_wall_timer(50ms, std::bind(&Scenarios::control, this));
    show_timer_ = create_wall_timer(100ms, std::bind(&Scenarios::show, this));
    panel_.title = "Gazebo və lövhə proqramları işə düşür";
    for (const auto & s : list_) {panel_.results.push_back({s.name, "", 0});}
    panel_.count = int(list_.size());
    worker_ = std::thread([this] {work();});
  }
  ~Scenarios() override {stop_ = true; if (worker_.joinable()) {worker_.join();}}

private:
  struct Scenario {std::string name, title, action; std::function<bool(std::string &, std::string &)> run;};
  struct Stopped : std::exception {};

  // ======================== what comes in
  void on_state(ros_gz_interfaces::msg::Float32Array::ConstSharedPtr m)
  {
    if (m->data.size() < 20) {return;}
    const auto & d = m->data;
    const std::lock_guard<std::mutex> g(mutex_);
    live_.t = d[0];
    live_.set[0] = d[1]; live_.set[1] = d[2];
    live_.v[0] = d[3]; live_.v[1] = d[4];
    live_.fault = int(d[7]); live_.wheel = int(d[8]); live_.ready = d[9] > 0.5f;
    live_.battery = d[10];
    live_.push = d[17];
    last_state_ = std::chrono::steady_clock::now();
    if (panel_.samples.empty() || live_.t - panel_.samples.back().t > 0.035) {
      panel_.samples.push_back({live_.t, (live_.set[0] + live_.set[1]) / 2, live_.v[0], live_.v[1]});
      while (panel_.samples.size() > 400) {panel_.samples.pop_front();}
    }
  }
  void on_real(nav_msgs::msg::Odometry::ConstSharedPtr m)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = "odom";
    t.child_frame_id = "base_footprint";
    t.transform.translation.x = m->pose.pose.position.x;
    t.transform.translation.y = m->pose.pose.position.y;
    t.transform.translation.z = m->pose.pose.position.z;
    t.transform.rotation = m->pose.pose.orientation;
    tf_.sendTransform(t);
    const std::lock_guard<std::mutex> g(mutex_);
    live_.real = {m->pose.pose.position.x, m->pose.pose.position.y, yaw_of(m->pose.pose.orientation)};
    have_real_ = true;
    extend(real_path_, live_.real, m->pose.pose.position.z);
  }
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr m)
  {
    const std::lock_guard<std::mutex> g(mutex_);
    live_.odom = {m->pose.pose.position.x, m->pose.pose.position.y, yaw_of(m->pose.pose.orientation)};
    have_odom_ = true;
    extend(odom_path_, odometry_here(), 0.0);
  }
  // the odometry, laid over the true pose where the test began
  Pose odometry_here() const
  {
    const double turn = begin_real_.yaw - begin_odom_.yaw, c = std::cos(turn), s = std::sin(turn);
    const double dx = live_.odom.x - begin_odom_.x, dy = live_.odom.y - begin_odom_.y;
    return {begin_real_.x + c * dx - s * dy, begin_real_.y + s * dx + c * dy, wrap(live_.odom.yaw + turn)};
  }
  void extend(nav_msgs::msg::Path & path, const Pose & at, double z)
  {
    if (!path.poses.empty()) {
      const auto & l = path.poses.back().pose.position;
      if (std::hypot(l.x - at.x, l.y - at.y) < 0.01) {return;}
    }
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "odom";
    p.pose.position.x = at.x; p.pose.position.y = at.y; p.pose.position.z = z + 0.02;
    p.pose.orientation.w = 1;
    path.poses.push_back(p);
  }

  // ======================== driving
  enum class Mode {kStop, kLane, kTurn};
  void control()
  {
    geometry_msgs::msg::Twist t;
    {
      const std::lock_guard<std::mutex> g(mutex_);
      if (mode_ == Mode::kLane) {                      // along the line y = 0
        t.linear.x = speed_;
        t.angular.z = std::clamp(-1.5 * live_.real.yaw - 1.2 * live_.real.y * speed_, -0.6, 0.6);
      } else if (mode_ == Mode::kTurn) {
        t.angular.z = speed_;
      }
    }
    cmd_pub_->publish(t);
  }
  Live live() {const std::lock_guard<std::mutex> g(mutex_); return live_;}
  void set_mode(Mode m, double v) {const std::lock_guard<std::mutex> g(mutex_); mode_ = m; speed_ = v;}
  void halt() {set_mode(Mode::kStop, 0);}
  void pause(double s)                                 // simulated seconds
  {
    const double until = live().t + s;
    while (live().t < until) {tick();}
  }
  void tick()
  {
    if (stop_ || !rclcpp::ok()) {throw Stopped();}
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  bool wait(const std::function<bool(const Live &)> & is, double at_most)
  {
    const double until = live().t + at_most;
    while (!is(live())) {
      if (live().t > until) {return false;}
      tick();
    }
    return true;
  }
  bool wait_still(double at_most)
  {
    double since = -1;
    return wait([&](const Live & l) {
               const bool still = std::fabs(l.v[0]) < 0.01 && std::fabs(l.v[1]) < 0.01;
               if (!still) {since = -1;} else if (since < 0) {since = l.t;}
               return since >= 0 && l.t - since > 0.3;
             }, at_most);
  }
  // to a place on the lane, forwards or backwards
  void go_to(double x, double v)
  {
    const double dir = x > live().real.x ? 1 : -1;
    set_mode(Mode::kLane, dir * v);
    wait([&](const Live & l) {return dir * (x - l.real.x) < v * v / 2 + 0.05 || l.fault;}, 30);
    halt();
    wait_still(5);
  }
  void straighten()
  {
    for (int i = 0; i < 4; i++) {
      const double e = live().real.yaw;
      if (std::fabs(e) < 0.03) {break;}
      set_mode(Mode::kTurn, e > 0 ? -0.5 : 0.5);
      wait([&](const Live & l) {return std::fabs(l.real.yaw) < 0.02 + 0.06 * (std::fabs(e) > 0.1) || l.real.yaw * e < 0;}, 20);
      halt();
      wait_still(5);
    }
  }
  // gets up to speed with enough lane ahead; returns the direction
  double cruise(double v, double for_s = 1.0)
  {
    const double need = v * v / 1.6 + v * for_s + 1.8, dir = live().real.x + need < 7.3 ? 1 : -1;
    set_mode(Mode::kLane, dir * v);
    wait([&](const Live & l) {return dir * (l.v[0] + l.v[1]) / 2 > v - 0.05;}, 6);
    pause(for_s);
    return dir;
  }
  void inject(const std::string & s) {std_msgs::msg::String m; m.data = s; inject_pub_->publish(m);}
  // makes the fault; what follows is measured from here
  void fault_now(const std::string & command, const std::string & label)
  {
    inject(command);
    const std::lock_guard<std::mutex> g(mutex_);
    from_ = live_.real;
    measuring_ = true;
    measured_ = false;
    panel_.events.push_back({live_.t, label});
  }
  double rolled()                                      // until both wheels stand
  {
    wait_still(20);
    const std::lock_guard<std::mutex> g(mutex_);
    to_ = live_.real;
    measuring_ = false;
    measured_ = true;
    panel_.events.push_back({live_.t, "dayandı"});
    return std::hypot(to_.x - from_.x, to_.y - from_.y);
  }
  double turned() const {return std::fabs(wrap(to_.yaw - from_.yaw)) * 180 / M_PI;}
  // everything whole again, commands at zero: the fault must go by itself
  bool recover()
  {
    halt();
    inject("normal");
    const bool ok = wait([](const Live & l) {return l.ready && l.fault == 0 && l.bridge_fault.empty();}, 8);
    pause(0.5);
    return ok;
  }
  void note(const std::string & outcome) {const std::lock_guard<std::mutex> g(mutex_); panel_.outcome = outcome;}

  // ======================== the tests
  const std::vector<Scenario> list_ = {
    {"Düz sürüş", "Düz sürüş və dayanma", "1 m/s ilə sürür, sonra adi qaydada dayanır",
      [this](std::string & value, std::string & text) {
        cruise(1.0, 2.5);
        halt(); wait_still(5);
        const double stopped_at = live().real.x;
        double swing = 0;
        wait([&](const Live & l) {swing = std::max(swing, std::fabs(l.real.x - stopped_at)); return false;}, 2.5);
        Pose o; Live l;
        {const std::lock_guard<std::mutex> g(mutex_); o = odometry_here(); l = live_;}
        const double off = std::hypot(o.x - l.real.x, o.y - l.real.y), way = std::fabs(l.real.x - begin_real_.x);
        value = num(off * 100, 1) + " sm";
        text = num(way, 1) + " m yolda odometriya " + num(off * 100, 1) + " sm səhv etdi, dayanandan sonra yellənmə " +
          num(swing * 1000, 0) + " mm";
        return off < 0.05 && swing < 0.005 && l.fault == 0;
      }},
    {"Yerində dönmə", "Yerində tam dönmə", "Öz yerində 360° dönür",
      [this](std::string & value, std::string & text) {
        double sum = 0, last = live().real.yaw, sum_odo = 0, last_odo = live().odom.yaw;
        set_mode(Mode::kTurn, 0.9);
        auto add = [&](const Live & l) {
            sum += wrap(l.real.yaw - last); last = l.real.yaw;
            sum_odo += wrap(l.odom.yaw - last_odo); last_odo = l.odom.yaw;
            return sum > 2 * M_PI - 0.25 || l.fault != 0;
          };
        wait(add, 15);
        halt();
        const double until = live().t + 2;
        wait([&](const Live & l) {add(l); return l.t > until;}, 5);
        const double off = std::fabs(sum - sum_odo) * 180 / M_PI;
        value = num(off, 1) + "°";
        text = num(sum * 180 / M_PI, 0) + "° döndü, təkərlərə görə " + num(sum_odo * 180 / M_PI, 0) + "°: fərq " + num(off, 1) + "°";
        return off < 8 && live().fault == 0;
      }},
    {"RX/TX kabeli çıxır", "Sürüş vaxtı RX/TX kabeli çıxır", "1.39 m/s sürətdə ESP32 ilə lövhə arasındakı naqillər çıxarılır",
      [this](std::string & value, std::string & text) {
        cruise(1.38);
        fault_now("uart_cut 1", "kabel çıxdı");
        const double d = rolled();
        const int f = live().fault;
        pause(1.0);
        value = num(d, 2) + " m";
        text = "Lövhə özü əyləc etdi: " + num(d, 2) + " m-ə dayandı (köhnə proqram modeldə ~4 m yuvarlanırdı)";
        return d < 0.9 && f == 7;
      }},
    {"Holl kabeli çıxır", "Sol təkərin datçik kabeli çıxır", "1 m/s sürətdə sol mühərrikin holl datçikləri kəsilir",
      [this](std::string & value, std::string & text) {
        cruise(1.0);
        fault_now("hall_left 1", "datçik kəsildi");
        const double d = rolled();
        const Live l = live();
        pause(1.0);
        value = num(d, 2) + " m";
        text = "İki təkər də dayandı: " + num(d, 2) + " m, robot " + num(turned(), 0) + "° döndü. Xəta: sol təkərin datçiki";
        return d < 0.9 && l.fault == 8 && l.wheel == 1;
      }},
    {"Sol təkər ilişir", "Sol təkər ilişir", "0.5 m/s sürətdə sol təkərə nəsə ilişir, fırlana bilmir",
      [this](std::string & value, std::string & text) {
        cruise(0.5);
        fault_now("lock_left 1", "təkər ilişdi");
        wait([](const Live & l) {return l.fault != 0;}, 6);
        const double d = rolled();
        const Live l = live();
        pause(1.0);
        value = num(turned(), 0) + "°";
        text = "Sağ təkər də dayandırıldı: " + num(d, 2) + " m, robot " + num(turned(), 0) + "° döndü";
        return turned() < 90 && (l.fault == 1 || l.fault == 12);
      }},
    {"Lövhə sönüb yanır", "Hoverbord lövhəsi sürüşdə sönüb yanır", "1 m/s sürətdə lövhənin qidası 0.3 saniyə kəsilir",
      [this](std::string & value, std::string & text) {
        cruise(1.0);
        fault_now("board_off 0.3", "qida kəsildi");
        const double d = rolled();
        const int f = live().fault;
        pause(1.0);
        value = num(d, 2) + " m";
        text = "Lövhə qayıdanda təkərin sürətindən yumşaq əyləc etdi: cəmi " + num(d, 2) + " m";
        return d < 1.3 && f == 7;
      }},
    {"Batareya zəifdir", "Batareya zəifləyir", "Sürüş vaxtı gərginlik 18.5 V-a düşür (hədd 19 V, 5 saniyə)",
      [this](std::string & value, std::string & text) {
        cruise(0.5, 0.3);
        fault_now("battery 18.5", "18.5 V");
        wait([](const Live & l) {return l.fault != 0;}, 8);
        const double d = rolled();
        const int f = live().fault;
        pause(1.0);
        value = f == 10 ? "dayandı" : "dayanmadı";
        text = "Robot " + num(d, 1) + " m sonra özü dayandı, xəta: batareya zəifdir";
        return f == 10;
      }},
    {"UART-da küy", "UART-da küy", "Naqildə hər 100 baytdan biri zədələnir",
      [this](std::string & value, std::string & text) {
        inject("noise 0.01");
        {const std::lock_guard<std::mutex> g(mutex_); panel_.events.push_back({live_.t, "küy başladı"});}
        const double dir = cruise(0.6, 0.5);
        double worst = 0; bool fault = false;
        wait([&](const Live & l) {
            worst = std::max(worst, std::fabs(dir * (l.v[0] + l.v[1]) / 2 - 0.6)); fault = fault || l.fault; return false;
          }, 3.5);
        halt(); wait_still(5);
        value = num(worst, 2) + " m/s";
        text = "Sürüş kəsilmədi, sürət ən çox " + num(worst, 2) + " m/s dəyişdi, zədəli kadrlar atıldı";
        return !fault && worst < 0.08;
      }},
    {"Əllə itələmə", "Dayanan robotu itələyirlər", "Robota 1 saniyə 60 N qüvvə verilir",
      [this](std::string & value, std::string & text) {
        pause(0.5);
        fault_now("push 60 1", "itələmə");
        pause(1.1);
        const double far = std::fabs(live().real.x - from_.x);
        const double d = rolled();
        pause(0.5);
        value = num(d * 100, 0) + " sm";
        text = "Yumşaq yol verdi: " + num(far * 100, 0) + " sm getdi, buraxılanda " + num((far - d) * 100, 0) + " sm geri qayıtdı";
        return d > 0.01 && far - d < 0.06 && live().fault == 0;
      }},
    {"Yoxuşda durma", "8 % yoxuşda dayanma", "Yoxuşun ortasında dayanır və 4 saniyə durur",
      [this](std::string & value, std::string & text) {
        go_to(9.3, 0.5);
        const double x = live().real.x;
        {const std::lock_guard<std::mutex> g(mutex_); panel_.events.push_back({live_.t, "yoxuşda durur"});}
        pause(4.0);
        const Live l = live();
        const double creep = std::fabs(l.real.x - x);
        value = num(creep * 1000, 0) + " mm";
        text = "4 saniyədə " + num(creep * 1000, 1) + " mm sürüşdü";
        const bool ok = l.real.x > 8.5 && creep < 0.02 && l.fault == 0;
        note(text);
        go_to(6.5, 0.5);
        return ok;
      }},
  };

  void work()
  {
    try {
      while (!(have_real_ && have_odom_ && live().ready)) {tick();}
      pause(2.0);
      for (int round = 0; round == 0 || repeat_; round++) {
        {
          const std::lock_guard<std::mutex> g(mutex_);
          for (auto & r : panel_.results) {r.value.clear(); r.state = 0;}
        }
        int passed = 0;
        for (size_t i = 0; i < list_.size(); i++) {
          const Scenario & s = list_[i];
          straighten();
          {
            const std::lock_guard<std::mutex> g(mutex_);
            panel_.number = int(i) + 1;
            panel_.title = s.title; panel_.action = s.action; panel_.outcome.clear();
            panel_.results[i].state = 1;
            panel_.events.clear();
            begin_real_ = live_.real; begin_odom_ = live_.odom;
            real_path_.poses.clear(); odom_path_.poses.clear();
            measured_ = measuring_ = false;
          }
          pause(1.0);
          std::string value, text;
          bool ok = s.run(value, text);
          note(text);
          ok = recover() && ok;                        // and it must drive again afterwards
          {
            const std::lock_guard<std::mutex> g(mutex_);
            panel_.results[i].value = value;
            panel_.results[i].state = ok ? 2 : 3;
          }
          passed += ok;
          RCLCPP_INFO(get_logger(), "%s %zu. %s: %s", ok ? "PASS" : "FAIL", i + 1, s.name.c_str(), text.c_str());
          pause(2.0);
        }
        {
          const std::lock_guard<std::mutex> g(mutex_);
          panel_.number = panel_.count;
          panel_.title = std::to_string(passed) + " / " + std::to_string(list_.size()) + " sınaq keçdi";
          panel_.action = repeat_ ? "Sınaqlar bir azdan yenidən başlayacaq" : "Sınaqlar bitdi";
          panel_.outcome.clear();
        }
        RCLCPP_INFO(get_logger(), "round %d: %d of %zu passed", round + 1, passed, list_.size());
        pause(8.0);
      }
    } catch (const Stopped &) {
    }
  }

  // ======================== what is shown
  static std::string status_text(const Live & l)
  {
    if (l.fault) {
      return "Dayandırıldı: " + fault_text(l.fault, l.wheel);
    }
    if (!l.ready) {return "Lövhə hazır deyil";}
    return std::fabs(l.v[0]) + std::fabs(l.v[1]) > 0.04 ? "Sürür" : "Durur, hazırdır";
  }

  visualization_msgs::msg::Marker marker(const char * ns, int id, int type, float r, float g, float b, float a = 1)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "odom";
    m.ns = ns; m.id = id; m.type = type;
    m.pose.orientation.w = 1;
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = a;
    return m;
  }
  static geometry_msgs::msg::Point point(double x, double y, double z)
  {
    geometry_msgs::msg::Point p; p.x = x; p.y = y; p.z = z; return p;
  }

  void show()
  {
    PanelData d;
    Live l;
    Pose from, to;
    bool measuring, measured;
    nav_msgs::msg::Path real, odo;
    {
      const std::lock_guard<std::mutex> g(mutex_);
      l = live_;
      panel_.now = l.t; panel_.battery = l.battery;
      panel_.lamp = l.fault ? 2 : (l.ready ? 1 : 0);
      panel_.status = status_text(l);
      d = panel_;
      from = from_; to = measuring_ ? l.real : to_;
      measuring = measuring_; measured = measured_;
      real = real_path_; odo = odom_path_;
    }
    sensor_msgs::msg::Image img;
    img.header.stamp = now();
    img.header.frame_id = "odom";
    img.width = kPanelWidth; img.height = kPanelHeight; img.step = kPanelWidth * 3;
    img.encoding = "rgb8";
    img.data = panel_draw(d, kPanelWidth, kPanelHeight);
    image_pub_->publish(std::move(img));
    real.header.frame_id = odo.header.frame_id = "odom";
    real_pub_->publish(real);
    odom_pub_->publish(odo);

    using M = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray a;
    auto lane = marker("lane", 0, M::LINE_LIST, 0.55f, 0.55f, 0.55f, 0.9f);
    lane.scale.x = 0.02;
    for (int x = -2; x <= 8; x++) {lane.points.push_back(point(x, -0.8, 0)); lane.points.push_back(point(x, 0.8, 0));}
    for (double y : {-0.8, 0.8}) {
      lane.points.push_back(point(-2, y, 0)); lane.points.push_back(point(8, y, 0));
      lane.points.push_back(point(8, y, 0)); lane.points.push_back(point(10.5, y, 0.2));
      lane.points.push_back(point(10.5, y, 0.2)); lane.points.push_back(point(12.5, y, 0.2));
    }
    a.markers.push_back(lane);
    for (int x = -2; x <= 8; x++) {
      auto t = marker("metres", x + 10, M::TEXT_VIEW_FACING, 0.7f, 0.7f, 0.7f);
      t.pose.position = point(x, -1.05, 0.05); t.scale.z = 0.18; t.text = std::to_string(x) + "m";
      a.markers.push_back(t);
    }
    for (int i = 0; i < 3; i++) {                      // where it happened, how far it rolled
      auto m = marker("stop", i, i == 0 ? M::CYLINDER : (i == 1 ? M::ARROW : M::TEXT_VIEW_FACING), 0.86f, 0.24f, 0.24f);
      if (!measuring && !measured) {m.action = M::DELETE;}
      if (i == 0) {
        m.pose.position = point(from.x, from.y, 0.4); m.scale.x = m.scale.y = 0.03; m.scale.z = 0.8;
      } else if (i == 1) {
        m.points = {point(from.x, from.y - 0.55, 0.05), point(to.x, to.y - 0.55, 0.05)};
        m.scale.x = 0.05; m.scale.y = 0.12; m.scale.z = 0.12;
        if (std::hypot(to.x - from.x, to.y - from.y) < 0.02) {m.action = M::DELETE;}
      } else {
        m.color.r = m.color.g = m.color.b = 1;
        m.pose.position = point((from.x + to.x) / 2, (from.y + to.y) / 2, 1.0); m.scale.z = 0.3;
        m.text = num(std::hypot(to.x - from.x, to.y - from.y), 2) + "m";
      }
      a.markers.push_back(m);
    }
    auto hand = marker("push", 0, M::ARROW, 0.98f, 0.7f, 0.08f);
    if (l.push == 0) {hand.action = M::DELETE;}
    hand.points = {point(l.real.x - 0.95, l.real.y, 0.25), point(l.real.x - 0.3, l.real.y, 0.25)};
    hand.scale.x = 0.06; hand.scale.y = 0.15; hand.scale.z = 0.15;
    a.markers.push_back(hand);
    marker_pub_->publish(a);
  }

  std::mutex mutex_;
  Live live_;
  PanelData panel_;
  Pose begin_real_, begin_odom_, from_, to_;
  bool measuring_ = false, measured_ = false, repeat_ = true;
  std::atomic<bool> have_real_{false}, have_odom_{false}, stop_{false};
  Mode mode_ = Mode::kStop;
  double speed_ = 0;
  nav_msgs::msg::Path real_path_, odom_path_;
  std::chrono::steady_clock::time_point last_state_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr inject_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr real_pub_, odom_pub_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Float32Array>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr real_sub_, odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_, show_timer_;
  std::thread worker_;
};
}  // namespace hover

int main(int argc, char ** argv)
{
  hover::panel_init(argc, argv);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hover::Scenarios>());
  rclcpp::shutdown();
  return 0;
}
