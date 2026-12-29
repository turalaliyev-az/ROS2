cmake_minimum_required(VERSION 3.16)
project(rover_tracks LANGUAGES CXX)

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
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rover_files REQUIRED)

# The ways, the points and their geometry, no ROS: unit tested.
add_library(tracks_core STATIC src/line.cpp src/track_book.cpp src/point_book.cpp)
target_include_directories(tracks_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(tracks_core PUBLIC nlohmann_json::nlohmann_json)
set_target_properties(tracks_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(tracks_node src/tracks_node.cpp)
target_link_libraries(tracks_node tracks_core rover_files::rover_files)
ament_target_dependencies(tracks_node rclcpp std_msgs geometry_msgs visualization_msgs tf2
  tf2_ros tf2_geometry_msgs)

# The global costmap layer of the virtual borders.
add_library(rover_tracks_corridor_layer SHARED src/corridor_layer.cpp)
target_link_libraries(rover_tracks_corridor_layer tracks_core)
ament_target_dependencies(rover_tracks_corridor_layer rclcpp std_msgs nav2_costmap_2d pluginlib)
pluginlib_export_plugin_description_file(nav2_costmap_2d corridor_layer.xml)

install(TARGETS tracks_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS rover_tracks_corridor_layer LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_line test/test_line.cpp)
  target_link_libraries(test_line tracks_core)
  ament_add_gtest(test_track_book test/test_track_book.cpp)
  target_link_libraries(test_track_book tracks_core)
  ament_add_gtest(test_point_book test/test_point_book.cpp)
  target_link_libraries(test_point_book tracks_core)
  ament_add_gtest(test_corridor_layer test/test_corridor_layer.cpp)
  ament_target_dependencies(test_corridor_layer rclcpp std_msgs nav2_costmap_2d pluginlib)
  target_link_libraries(test_corridor_layer nlohmann_json::nlohmann_json
    rover_tracks_corridor_layer)
endif()

ament_package()
