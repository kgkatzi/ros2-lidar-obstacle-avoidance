cmake_minimum_required(VERSION 3.8)
project(ar_sim_lite)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(ar_world_model STATIC src/world_model.cpp)
set_target_properties(ar_world_model PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(ar_world_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

add_executable(lite_sim_node src/lite_sim_node.cpp)
target_link_libraries(lite_sim_node ar_world_model)
ament_target_dependencies(lite_sim_node rclcpp geometry_msgs nav_msgs sensor_msgs tf2_msgs std_msgs)

install(TARGETS lite_sim_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ar_controller REQUIRED)

  ament_add_gtest(test_world_model test/test_world_model.cpp)
  target_link_libraries(test_world_model ar_world_model)

  ament_add_gtest(test_closed_loop_core test/test_closed_loop_core.cpp TIMEOUT 120)
  target_link_libraries(test_closed_loop_core ar_world_model ar_controller::ar_controller_core)
endif()

ament_package()
