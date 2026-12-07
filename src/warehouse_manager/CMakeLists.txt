cmake_minimum_required(VERSION 3.16)
project(warehouse_manager LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Werror)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(warehouse_interfaces REQUIRED)
find_package(warehouse_sim REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(Threads REQUIRED)

# Inventory, order flow and web server: no ROS.
add_library(manager_core STATIC src/inventory.cpp src/order_engine.cpp src/web_server.cpp)
target_include_directories(manager_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(manager_core PUBLIC warehouse_sim::warehouse_core SQLite::SQLite3
  Boost::system Threads::Threads)

add_executable(warehouse_manager src/manager_node.cpp)
target_link_libraries(warehouse_manager manager_core nlohmann_json::nlohmann_json)
ament_target_dependencies(warehouse_manager rclcpp rclcpp_action ament_index_cpp
  warehouse_interfaces)

install(TARGETS warehouse_manager DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY web launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_warehouse_manager test/test_engine.cpp test/test_web_server.cpp)
  target_link_libraries(test_warehouse_manager manager_core)
endif()

ament_package()
