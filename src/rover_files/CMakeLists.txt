cmake_minimum_required(VERSION 3.16)
project(rover_files LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion -Werror)

find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)

add_library(rover_files STATIC src/safe_json.cpp)
target_include_directories(rover_files PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(rover_files PUBLIC nlohmann_json::nlohmann_json)
set_target_properties(rover_files PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS rover_files EXPORT export_rover_files ARCHIVE DESTINATION lib)
ament_export_targets(export_rover_files HAS_LIBRARY_TARGET)
ament_export_dependencies(nlohmann_json)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safe_json test/test_safe_json.cpp)
  target_link_libraries(test_safe_json rover_files)
endif()

ament_package()
