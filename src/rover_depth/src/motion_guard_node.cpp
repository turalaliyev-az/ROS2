// The motion guard node (motion_guard_node.hpp).

#include <memory>

#include "motion_guard_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_depth::MotionGuardNode>());
  rclcpp::shutdown();
  return 0;
}
