cmake_minimum_required(VERSION 3.16)
project(rover_localization LANGUAGES CXX)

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
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Scan matching and the localization map, no ROS: unit tested.
add_library(localization_core STATIC src/field.cpp src/scan_match.cpp src/localization_map.cpp)
target_include_directories(localization_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(localization_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(loc_keeper src/loc_keeper_node.cpp)
target_link_libraries(loc_keeper localization_core)
ament_target_dependencies(loc_keeper rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2
  tf2_ros)

install(TARGETS loc_keeper RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_match test/test_scan_match.cpp)
  target_link_libraries(test_scan_match localization_core)
  ament_add_gtest(test_localization_map test/test_localization_map.cpp)
  target_link_libraries(test_localization_map localization_core)
endif()

ament_package()
