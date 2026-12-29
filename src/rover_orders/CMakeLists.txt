cmake_minimum_required(VERSION 3.16)
project(rover_orders LANGUAGES CXX)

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
find_package(nlohmann_json REQUIRED)
find_package(rover_files REQUIRED)

# The orders, no ROS: unit tested.
add_library(orders_core STATIC src/order_book.cpp)
target_include_directories(orders_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(orders_core PUBLIC nlohmann_json::nlohmann_json)
set_target_properties(orders_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(orders_node src/orders_node.cpp)
target_link_libraries(orders_node orders_core rover_files::rover_files)
ament_target_dependencies(orders_node rclcpp std_msgs)

install(TARGETS orders_node RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_order_book test/test_order_book.cpp)
  target_link_libraries(test_order_book orders_core)
endif()

ament_package()
