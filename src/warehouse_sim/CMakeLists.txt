cmake_minimum_required(VERSION 3.16)
project(warehouse_sim LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)   # the index and the simulation run optimised by default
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
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

# The machine's logic, no ROS: also what the real stacker's controller will run.
add_library(warehouse_core STATIC src/rack.cpp src/axis.cpp src/stacker.cpp src/rack_index.cpp
  src/route_graph.cpp src/amr.cpp src/floor_map.cpp)
target_include_directories(warehouse_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(warehouse_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(stacker_sim src/stacker_sim_node.cpp)
target_link_libraries(stacker_sim warehouse_core)
ament_target_dependencies(stacker_sim rclcpp rclcpp_action warehouse_interfaces
  visualization_msgs geometry_msgs std_msgs std_srvs tf2_ros)

add_executable(amr_sim src/amr_sim_node.cpp)
target_link_libraries(amr_sim warehouse_core)
ament_target_dependencies(amr_sim rclcpp rclcpp_action warehouse_interfaces visualization_msgs
  geometry_msgs)

find_package(sensor_msgs REQUIRED)
add_executable(floor_lidar_sim src/floor_lidar_sim_node.cpp)
target_link_libraries(floor_lidar_sim warehouse_core)
ament_target_dependencies(floor_lidar_sim rclcpp sensor_msgs geometry_msgs tf2_ros)

find_package(yaml-cpp REQUIRED)
add_executable(warehouse_map_gen src/warehouse_map_gen.cpp)
target_link_libraries(warehouse_map_gen warehouse_core yaml-cpp)

add_executable(warehouse_cli src/warehouse_cli.cpp)
ament_target_dependencies(warehouse_cli rclcpp rclcpp_action warehouse_interfaces std_srvs)

install(TARGETS stacker_sim amr_sim floor_lidar_sim warehouse_cli warehouse_map_gen DESTINATION lib/${PROJECT_NAME})
install(TARGETS warehouse_core EXPORT export_warehouse_core ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_warehouse_core test/test_axis.cpp test/test_rack.cpp test/test_stacker.cpp
    test/test_rack_index.cpp test/test_amr.cpp test/test_floor_map.cpp)
  target_link_libraries(test_warehouse_core warehouse_core)
endif()

ament_export_include_directories(include)
ament_export_targets(export_warehouse_core)
ament_package()
