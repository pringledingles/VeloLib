# Dependency-free C++ test/bench bootstrap. Runs the same odometry core
# the robot will run, so CI failures are meaningful.
cmake_minimum_required(VERSION 3.16)
project(VeloLibTests CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(velolib_core
    ../src/odometry.cpp
    ../src/calibration.cpp)
target_include_directories(velolib_core PUBLIC ../include)

add_executable(test_core
    test_main.cpp sim.cpp)
target_link_libraries(test_core PRIVATE velolib_core)
target_compile_options(test_core PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_test(NAME core COMMAND test_core)
