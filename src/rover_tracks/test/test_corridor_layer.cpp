// The layer inside a real layered costmap: borders up, kept, and down again.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"

#include "../src/corridor_layer.hpp"

using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::LETHAL_OBSTACLE;

class Layer : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node = std::make_shared<nav2_util::LifecycleNode>("corridor_test");
    node->declare_parameter("corridor.topic", "/tracks_test/corridor");
    node->declare_parameter("corridor.forget_s", 1.0);
    pub = node->create_publisher<std_msgs::msg::String>(
      "/tracks_test/corridor", rclcpp::QoS(1).transient_local().reliable());
    sub = node->create_subscription<std_msgs::msg::Int64>(
      "/tracks_test/corridor_shown", 10,
      [this](std_msgs::msg::Int64::SharedPtr m) {shown = m->data;});
    pub->on_activate();
    costmap = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", false, false);
    layer = std::make_shared<rover_tracks::CorridorLayer>();
    costmap->addPlugin(layer);
    layer->initialize(costmap.get(), "corridor", nullptr, node, nullptr);
    costmap->resizeMap(200, 100, 0.05, 0.0, 0.0);    // 10 x 5 m
  }

  void send(const std::string & text)
  {
    std_msgs::msg::String m;
    m.data = text;
    pub->publish(m);
    spin(0.3);
  }
  void spin(double seconds)
  {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < until) {
      rclcpp::spin_some(node->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
  unsigned char cost(double x, double y)
  {
    return costmap->getCostmap()->getCost(
      static_cast<unsigned int>(x / 0.05), static_cast<unsigned int>(y / 0.05));
  }
  void update() {costmap->updateMap(1.0, 1.0, 0.0);}

  const std::string way =
    R"({"id": 7, "frame": "map", "line": [[1, 2], [9, 2]], "left": 1.0, "right": 0.7})";
  std::shared_ptr<nav2_util::LifecycleNode> node;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr pub;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr sub;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> costmap;
  std::shared_ptr<rover_tracks::CorridorLayer> layer;
  int64_t shown = 0;
};

TEST_F(Layer, without_a_way_it_is_not_there)
{
  update();
  EXPECT_EQ(cost(5.0, 4.5), FREE_SPACE);
  EXPECT_TRUE(costmap->isCurrent());
}

TEST_F(Layer, everything_outside_the_borders_is_an_obstacle)
{
  update();
  send(way);
  EXPECT_EQ(shown, 0);                     // not drawn yet: not said
  update();
  spin(0.2);
  EXPECT_EQ(shown, 7);
  EXPECT_LT(cost(5.0, 2.9), 201);
  EXPECT_EQ(cost(5.0, 3.1), LETHAL_OBSTACLE);
  EXPECT_LT(cost(5.0, 1.4), 201);
  EXPECT_EQ(cost(5.0, 1.2), LETHAL_OBSTACLE);
  EXPECT_EQ(cost(0.2, 4.8), LETHAL_OBSTACLE);
}

TEST_F(Layer, near_the_line_is_cheapest)
{
  send(way);
  update();
  EXPECT_LT(cost(5.0, 2.02), 30);
  EXPECT_LT(cost(5.0, 2.12), 128);         // a leg the straightener may take
  EXPECT_GT(cost(5.0, 2.22), 128);         // one it may not
  EXPECT_GT(cost(5.0, 1.62), 128);
  EXPECT_GT(cost(5.0, 2.8), cost(5.0, 2.5));
}

TEST_F(Layer, clearing_the_costmap_does_not_open_them)
{
  send(way);
  update();
  costmap->getCostmap()->resetMap(0, 0, 200, 100);   // what "clear entirely" does
  layer->reset();
  EXPECT_FALSE(costmap->isCurrent());      // the planner waits
  update();
  EXPECT_TRUE(costmap->isCurrent());
  EXPECT_EQ(cost(5.0, 3.1), LETHAL_OBSTACLE);
}

TEST_F(Layer, taken_down_nothing_of_them_stays)
{
  send(way);
  update();
  send(R"({"id": 8, "frame": "map"})");
  spin(0.1);
  EXPECT_NE(shown, 8);                     // still in the planner's map
  update();
  spin(0.2);
  EXPECT_EQ(shown, 8);                     // gone: other goals may be sent
  for (unsigned int j = 0; j < 100; ++j) {
    for (unsigned int i = 0; i < 200; ++i) {
      ASSERT_EQ(costmap->getCostmap()->getCost(i, j), FREE_SPACE);
    }
  }
}

TEST_F(Layer, a_map_of_another_size_gets_them_too)
{
  send(way);
  update();
  costmap->resizeMap(240, 120, 0.05, -1.0, -0.5);
  update();
  EXPECT_EQ(cost(5.0 + 1.0, 3.1 + 0.5), LETHAL_OBSTACLE);
  EXPECT_LT(cost(5.0 + 1.0, 2.5 + 0.5), 201);
}

TEST_F(Layer, nobody_sends_them_any_more)
{
  send(way);
  update();
  spin(1.2);
  update();
  EXPECT_EQ(cost(5.0, 3.1), FREE_SPACE);
  send(way);                               // it is back
  update();
  EXPECT_EQ(cost(5.0, 3.1), LETHAL_OBSTACLE);
}

TEST_F(Layer, nonsense_and_another_frame_are_left_out)
{
  send("{");
  send(R"({"id": 9, "frame": "odom", "line": [[1, 2], [9, 2]], "left": 1.0, "right": 1.0})");
  update();
  spin(0.2);
  EXPECT_EQ(cost(5.0, 3.1), FREE_SPACE);
  EXPECT_EQ(shown, 0);
}
