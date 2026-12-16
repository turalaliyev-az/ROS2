#include "depth_terrain.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_depth::DepthTerrain>());
  rclcpp::shutdown();
  return 0;
}
