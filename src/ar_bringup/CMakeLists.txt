cmake_minimum_required(VERSION 3.8)
project(ar_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf worlds config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # Static consistency checks (SDF <-> YAML <-> URDF <-> bridge configs): fast, no ROS runtime.
  ament_add_pytest_test(test_world_consistency test/test_world_consistency.py)

  # Closed loop with the real executables (lite simulator + controller), ~45 s.
  add_launch_test(test/test_closed_loop.py TIMEOUT 120)
endif()

ament_package()
