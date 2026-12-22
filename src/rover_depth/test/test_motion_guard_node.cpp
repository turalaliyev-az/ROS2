// motion_guard end to end, in a ROS domain of its own: a lidar scan with a
// wall just ahead, commands in, what reaches the motors out.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "../src/motion_guard_node.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

using namespace std::chrono_literals;

namespace
{

const char * kFootprint = "[[0.45,0.32],[0.45,-0.32],[-0.11,-0.32],[-0.11,0.32]]";

class Guard : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    std::vector<rclcpp::Parameter> overrides{
      {"footprint", std::string(kFootprint)},
      {"direction_check", false},
    };
    overrides.insert(overrides.end(), extra_.begin(), extra_.end());
    options.parameter_overrides(overrides);
    guard_ = std::make_shared<rover_depth::MotionGuardNode>(options);
    io_ = std::make_shared<rclcpp::Node>("guard_test_io");
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    cmd_pub_ = io_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    scan_pub_ = io_->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    hold_pub_ = io_->create_publisher<std_msgs::msg::Bool>("/safety/operator_stop", latched);
    out_sub_ = io_->create_subscription<geometry_msgs::msg::Twist>("cmd_vel_guarded", 10,
        [this](geometry_msgs::msg::Twist::SharedPtr m) {
          out_v_ = m->linear.x;
          out_w_ = m->angular.z;
          ++outs_;
        });
    status_sub_ = io_->create_subscription<std_msgs::msg::String>("/safety/guard", latched,
        [this](std_msgs::msg::String::SharedPtr m) {status_ = m->data;});
    tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(io_);
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "base_footprint";
    t.child_frame_id = "laser_frame";
    t.transform.translation.x = 0.16;   // the lidar sits ahead of the axle
    t.transform.rotation.w = 1.0;
    tf_->sendTransform(t);
    scan_timer_ = io_->create_wall_timer(50ms, [this] {if (lidar_on_) {send_scan();}});
    exec_.add_node(guard_);
    exec_.add_node(io_);
    spin_ = std::thread([this] {exec_.spin();});
    wait_for([this] {return status_.find("\"lidar\":true") != std::string::npos;}, 5s);
  }

  void TearDown() override
  {
    exec_.cancel();
    spin_.join();
  }

  // A wall across the way, `ahead` m in front of the nose (0.45 m ahead of the axle).
  void send_scan()
  {
    sensor_msgs::msg::LaserScan s;
    s.header.frame_id = "laser_frame";
    s.header.stamp = io_->now();
    s.angle_min = static_cast<float>(-M_PI);
    s.angle_increment = static_cast<float>(2.0 * M_PI / 720.0);
    s.angle_max = s.angle_min + 719.0f * s.angle_increment;
    s.range_min = 0.02f;
    s.range_max = 12.0f;
    const double x = 0.45 + wall_ahead_ - 0.16;   // the wall, from the lidar
    for (int i = 0; i < 720; ++i) {
      const double a = s.angle_min + static_cast<double>(i) * s.angle_increment;
      const double r = std::cos(a) > 0.05 ? x / std::cos(a) : INFINITY;
      s.ranges.push_back(std::abs(r * std::sin(a)) < 1.0 ? static_cast<float>(r) : INFINITY);
    }
    scan_pub_->publish(s);
  }

  template<typename F>
  bool wait_for(F done, std::chrono::milliseconds limit)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < end) {
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return done();
  }

  // Send a command a few times (as the joystick does) and give what came out.
  std::pair<double, double> drive(double v, double w)
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = v;
    cmd.angular.z = w;
    const int before = outs_;
    for (int i = 0; i < 3; ++i) {
      cmd_pub_->publish(cmd);
      std::this_thread::sleep_for(30ms);
    }
    wait_for([&] {return outs_ >= before + 3;}, 2s);
    return {out_v_.load(), out_w_.load()};
  }

  std::vector<rclcpp::Parameter> extra_;   // more parameters for the guard
  rclcpp::executors::MultiThreadedExecutor exec_;
  std::thread spin_;
  std::shared_ptr<rover_depth::MotionGuardNode> guard_;
  rclcpp::Node::SharedPtr io_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hold_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr out_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr scan_timer_;
  std::atomic<double> out_v_{NAN}, out_w_{NAN}, wall_ahead_{0.10};
  std::atomic<int> outs_{0};
  std::atomic<bool> lidar_on_{true};
  std::string status_;
};

// With a stand-in for Nav2's collision monitor, owner of the approach zone.
class GuardAndMonitor : public Guard
{
protected:
  void SetUp() override
  {
    monitor_ = std::make_shared<rclcpp::Node>("collision_monitor");
    monitor_->declare_parameter("FootprintApproach.enabled", true);
    exec_.add_node(monitor_);
    extra_ = {{"approach_zone", std::string("FootprintApproach")}};
    Guard::SetUp();
  }

  bool zone_on() {return monitor_->get_parameter("FootprintApproach.enabled").as_bool();}

  rclcpp::Node::SharedPtr monitor_;
};

}  // namespace

TEST_F(GuardAndMonitor, SomethingTouchingTheNoseHandsTheApproachZoneOverButBackingAwayWorks)
{
  ASSERT_TRUE(zone_on());
  wall_ahead_ = -0.02;   // 2 cm into the outline: Nav2's approach would hold everything
  EXPECT_TRUE(wait_for([this] {return !zone_on();}, 3s));
  EXPECT_TRUE(wait_for([this] {return status_.find("\"touching\":true") != std::string::npos;},
    2s));
  EXPECT_EQ(drive(0.1, 0.0).first, 0.0);     // further in: never
  EXPECT_EQ(drive(-0.1, 0.0).first, -0.1);   // away from it: yes
  wall_ahead_ = 0.10;
  EXPECT_TRUE(wait_for([this] {return zone_on();}, 3s));
}

TEST_F(Guard, AWallJustAheadStopsForwardButNotBackingOrTurning)
{
  auto out = drive(0.3, 0.0);
  EXPECT_EQ(out.first, 0.0);
  EXPECT_TRUE(wait_for([this] {
      return status_.find("\"forward\":\"lidar\"") != std::string::npos &&
      status_.find("\"why\":\"forward:lidar\"") != std::string::npos;
    }, 2s)) << status_;
  out = drive(-0.1, 0.0);
  EXPECT_DOUBLE_EQ(out.first, -0.1);
  // A slow turn on the spot keeps the swinging front corners 5 cm off it.
  out = drive(0.0, 0.2);
  EXPECT_DOUBLE_EQ(out.second, 0.2);
  // A fast one would swing them to 4 cm of it within its braking angle.
  out = drive(0.0, 0.5);
  EXPECT_EQ(out.second, 0.0);
  EXPECT_NE(status_.find("\"backward\":\"\""), std::string::npos) << status_;
  // With the wall further away the same command goes through.
  wall_ahead_ = 0.8;
  std::this_thread::sleep_for(200ms);
  out = drive(0.3, 0.0);
  EXPECT_DOUBLE_EQ(out.first, 0.3);
}

TEST_F(Guard, TheOperatorsStopHoldsEverythingUntilReleased)
{
  wall_ahead_ = 2.0;
  std::this_thread::sleep_for(200ms);
  std_msgs::msg::Bool hold;
  hold.data = true;
  hold_pub_->publish(hold);
  ASSERT_TRUE(wait_for([this] {return status_.find("\"hold\":true") != std::string::npos;}, 2s));
  EXPECT_EQ(drive(0.2, 0.0).first, 0.0);
  EXPECT_EQ(drive(-0.1, 0.0).first, 0.0);
  EXPECT_EQ(drive(0.0, 0.5).second, 0.0);
  hold.data = false;
  hold_pub_->publish(hold);
  ASSERT_TRUE(wait_for([this] {return status_.find("\"hold\":false") != std::string::npos;}, 2s));
  // The first command after the release goes straight through.
  EXPECT_DOUBLE_EQ(drive(0.2, 0.0).first, 0.2);
}

TEST_F(Guard, WithoutTheLidarNothingMoves)
{
  wall_ahead_ = 2.0;
  lidar_on_ = false;
  ASSERT_TRUE(wait_for([this] {return status_.find("\"lidar\":false") != std::string::npos;}, 3s));
  EXPECT_EQ(drive(-0.1, 0.0).first, 0.0);
  EXPECT_EQ(drive(0.0, 0.5).second, 0.0);
  EXPECT_NE(status_.find("lidar_missing"), std::string::npos) << status_;
  lidar_on_ = true;
  ASSERT_TRUE(wait_for([this] {return status_.find("\"lidar\":true") != std::string::npos;}, 3s));
  EXPECT_DOUBLE_EQ(drive(-0.1, 0.0).first, -0.1);
}

TEST_F(Guard, AStoppedCommandIsAlwaysPassedOn)
{
  std_msgs::msg::Bool hold;
  hold.data = true;
  hold_pub_->publish(hold);
  ASSERT_TRUE(wait_for([this] {return status_.find("\"hold\":true") != std::string::npos;}, 2s));
  const int before = outs_;
  auto out = drive(0.0, 0.0);
  EXPECT_GE(outs_, before + 3);
  EXPECT_EQ(out.first, 0.0);
  hold.data = false;
  hold_pub_->publish(hold);
  wait_for([this] {return status_.find("\"hold\":false") != std::string::npos;}, 2s);
}
