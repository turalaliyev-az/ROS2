cmake_minimum_required(VERSION 3.16)
project(rover_depth LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)   # every depth frame goes through it
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
# Eigen's own code trips -Wmaybe-uninitialized at -O2 (known false positives).
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion
  -Wno-maybe-uninitialized -Werror)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# The geometry, no ROS: unit tested on rendered depth images.
add_library(depth_core STATIC src/floor_calib.cpp src/terrain.cpp)
target_include_directories(depth_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_include_directories(depth_core SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIR})
set_target_properties(depth_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(depth_terrain src/depth_terrain_node.cpp)
target_link_libraries(depth_terrain depth_core)
ament_target_dependencies(depth_terrain rclcpp sensor_msgs std_msgs geometry_msgs tf2_ros)

add_executable(front_stop_gate src/front_stop_gate_node.cpp)
target_include_directories(front_stop_gate PRIVATE include)
ament_target_dependencies(front_stop_gate rclcpp geometry_msgs std_msgs)

# The last check before the motors: every command against the lidar and camera.
add_executable(motion_guard src/motion_guard_node.cpp)
target_include_directories(motion_guard PRIVATE include)
ament_target_dependencies(motion_guard rclcpp geometry_msgs sensor_msgs std_msgs nav_msgs tf2_ros)

install(TARGETS depth_terrain front_stop_gate motion_guard DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_depth test/test_lie.cpp test/test_floor_calib.cpp test/test_terrain.cpp
    test/test_front_stop.cpp test/test_motion_guard.cpp)
  target_link_libraries(test_depth depth_core)
  # The node end to end, in a ROS domain of its own.
  ament_add_gtest(test_depth_node test/test_node.cpp
    ENV ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TIMEOUT 60)
  target_link_libraries(test_depth_node depth_core)
  ament_target_dependencies(test_depth_node rclcpp sensor_msgs std_msgs geometry_msgs tf2_ros)
  ament_add_gtest(test_motion_guard_node test/test_motion_guard_node.cpp
    ENV ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TIMEOUT 90)
  target_include_directories(test_motion_guard_node PRIVATE include)
  ament_target_dependencies(test_motion_guard_node rclcpp sensor_msgs std_msgs geometry_msgs
    nav_msgs tf2_ros)
endif()

ament_package()
