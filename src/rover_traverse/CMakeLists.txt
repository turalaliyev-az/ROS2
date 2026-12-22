cmake_minimum_required(VERSION 3.16)
project(rover_traverse LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion -Werror)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_behaviors REQUIRED)

# The geometry on a costmap, no node: unit tested.
add_library(traverse_core STATIC src/straighten.cpp src/clearance.cpp src/footprint_fit.cpp
  src/unwedge.cpp)
target_include_directories(traverse_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(traverse_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(traverse_core nav2_costmap_2d)

# The smoother_server plugin.
add_library(rover_traverse_smoother SHARED src/straighten_smoother.cpp)
target_link_libraries(rover_traverse_smoother traverse_core)
ament_target_dependencies(rover_traverse_smoother rclcpp rclcpp_lifecycle nav_msgs geometry_msgs
  tf2 tf2_ros nav2_core nav2_costmap_2d pluginlib)
pluginlib_export_plugin_description_file(nav2_core straighten_plugin.xml)

# The BT nodes the navigator keeps the traverse by (plugin_lib_names):
# IsTraverseClear, TraverseForGoal.
add_library(rover_traverse_bt_nodes SHARED src/traverse_clear_condition.cpp
  src/traverse_for_goal_decorator.cpp)
target_link_libraries(rover_traverse_bt_nodes traverse_core)
target_compile_definitions(rover_traverse_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(rover_traverse_bt_nodes rclcpp nav_msgs geometry_msgs tf2_ros
  behaviortree_cpp nav2_msgs nav2_util nav2_costmap_2d)

# The global costmap layer of places the robot does not fit.
add_library(rover_traverse_keep_out_layer SHARED src/keep_out_layer.cpp)
ament_target_dependencies(rover_traverse_keep_out_layer rclcpp geometry_msgs nav2_costmap_2d
  pluginlib)
pluginlib_export_plugin_description_file(nav2_costmap_2d keep_out_layer.xml)

# The behavior_server recovery for a robot too near something to turn.
add_library(rover_traverse_unwedge SHARED src/unwedge_behavior.cpp)
target_link_libraries(rover_traverse_unwedge traverse_core)
ament_target_dependencies(rover_traverse_unwedge rclcpp rclcpp_lifecycle geometry_msgs tf2_ros
  nav2_behaviors nav2_core nav2_costmap_2d nav2_msgs nav2_util pluginlib)
pluginlib_export_plugin_description_file(nav2_core unwedge_plugin.xml)

install(TARGETS rover_traverse_smoother rover_traverse_bt_nodes rover_traverse_keep_out_layer
  rover_traverse_unwedge
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_straighten test/test_straighten.cpp)
  target_link_libraries(test_straighten traverse_core)
  ament_target_dependencies(test_straighten nav2_costmap_2d)
  ament_add_gtest(test_footprint_fit test/test_footprint_fit.cpp)
  target_link_libraries(test_footprint_fit traverse_core)
  ament_target_dependencies(test_footprint_fit nav2_costmap_2d)
  ament_add_gtest(test_unwedge test/test_unwedge.cpp)
  target_link_libraries(test_unwedge traverse_core)
  ament_target_dependencies(test_unwedge nav2_costmap_2d)
  ament_add_gtest(test_clearance test/test_clearance.cpp)
  target_link_libraries(test_clearance traverse_core)
  ament_target_dependencies(test_clearance nav2_costmap_2d)
endif()

ament_package()
