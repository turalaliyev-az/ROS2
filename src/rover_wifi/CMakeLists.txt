cmake_minimum_required(VERSION 3.16)
project(rover_wifi LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion -Werror)

find_package(ament_cmake REQUIRED)

# What NetworkManager says and when to switch: no I/O, unit tested.
add_library(wifi_core STATIC src/wifi.cpp)
target_include_directories(wifi_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

add_executable(rover_wifi_keeper src/keeper_main.cpp)
target_link_libraries(rover_wifi_keeper wifi_core)

install(TARGETS rover_wifi_keeper DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_wifi test/test_wifi.cpp)
  target_link_libraries(test_wifi wifi_core)
endif()

ament_package()
