cmake_minimum_required(VERSION 3.16)
project(rover_gazebo LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion -Werror)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(course_runner src/course_runner_node.cpp)
ament_target_dependencies(course_runner rclcpp rclcpp_action nav2_msgs std_msgs
  visualization_msgs tf2_ros)

install(TARGETS course_runner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch models rviz worlds DESTINATION share/${PROJECT_NAME})

ament_package()
