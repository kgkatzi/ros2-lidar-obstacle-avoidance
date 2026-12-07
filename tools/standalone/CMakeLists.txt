# Builds and runs the ROS-independent tests (controller logic, world model, closed loop).
# Needs only a C++17 compiler, CMake and GoogleTest (libgtest-dev). Useful for quick checks
# and CI without a ROS installation:   ./tools/run_core_tests.sh
cmake_minimum_required(VERSION 3.8)
project(ar_core_tests CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(GTest REQUIRED)
set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../src)

add_library(ar_controller_core STATIC ${ROOT}/ar_controller/src/avoidance_logic.cpp)
target_include_directories(ar_controller_core PUBLIC ${ROOT}/ar_controller/include)
add_library(ar_world_model STATIC ${ROOT}/ar_sim_lite/src/world_model.cpp)
target_include_directories(ar_world_model PUBLIC ${ROOT}/ar_sim_lite/include)

add_executable(test_avoidance_logic ${ROOT}/ar_controller/test/test_avoidance_logic.cpp)
target_link_libraries(test_avoidance_logic ar_controller_core GTest::gtest GTest::gtest_main)
add_executable(test_world_model ${ROOT}/ar_sim_lite/test/test_world_model.cpp)
target_link_libraries(test_world_model ar_world_model GTest::gtest GTest::gtest_main)
add_executable(test_closed_loop_core ${ROOT}/ar_sim_lite/test/test_closed_loop_core.cpp)
target_link_libraries(test_closed_loop_core ar_controller_core ar_world_model GTest::gtest GTest::gtest_main)

enable_testing()
add_test(NAME avoidance_logic COMMAND test_avoidance_logic)
add_test(NAME world_model COMMAND test_world_model)
add_test(NAME closed_loop_core COMMAND test_closed_loop_core)
