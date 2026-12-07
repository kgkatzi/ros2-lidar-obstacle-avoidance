cmake_minimum_required(VERSION 3.8)
project(ar_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ar_interfaces REQUIRED)

# 1) Pure C++ logic: no ROS dependency. Exported so other packages (tests) can reuse it.
add_library(ar_controller_core STATIC src/avoidance_logic.cpp)
set_target_properties(ar_controller_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(ar_controller_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 2) ROS 2 node (library so the node can be unit tested in-process).
add_library(ar_controller_node_lib STATIC src/controller_node.cpp)
set_target_properties(ar_controller_node_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(ar_controller_node_lib ar_controller_core)
ament_target_dependencies(ar_controller_node_lib rclcpp sensor_msgs geometry_msgs rcl_interfaces ar_interfaces)

add_executable(obstacle_avoidance_node src/main.cpp)
target_link_libraries(obstacle_avoidance_node ar_controller_node_lib)
ament_target_dependencies(obstacle_avoidance_node rclcpp)

install(TARGETS obstacle_avoidance_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS ar_controller_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_avoidance_logic test/test_avoidance_logic.cpp)
  target_link_libraries(test_avoidance_logic ar_controller_core)

  ament_add_gtest(test_controller_node test/test_controller_node.cpp TIMEOUT 90)
  target_link_libraries(test_controller_node ar_controller_node_lib)
  ament_target_dependencies(test_controller_node rclcpp sensor_msgs geometry_msgs ar_interfaces)

  ament_add_pytest_test(test_config_files test/test_config_files.py)
endif()

ament_export_targets(export_${PROJECT_NAME})
ament_export_include_directories(include)
ament_package()
