cmake_minimum_required(VERSION 3.16)
project(rover_warehouse LANGUAGES CXX)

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
find_package(rclcpp_action REQUIRED)
find_package(warehouse_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_srvs REQUIRED)

# Finding the bay in a scan, no ROS: unit tested on its own.
add_library(bay_core STATIC src/bay_fit.cpp)
target_include_directories(bay_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(bay_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(bay_detector src/bay_detector_node.cpp)
target_link_libraries(bay_detector bay_core)
ament_target_dependencies(bay_detector rclcpp geometry_msgs sensor_msgs std_msgs tf2_ros)

add_executable(rover_adapter src/rover_adapter_node.cpp)
ament_target_dependencies(rover_adapter rclcpp rclcpp_action warehouse_interfaces geometry_msgs
  std_msgs std_srvs nav2_msgs tf2_ros)

install(TARGETS bay_detector rover_adapter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bay_fit test/test_bay_fit.cpp)
  target_link_libraries(test_bay_fit bay_core)
endif()

ament_package()
