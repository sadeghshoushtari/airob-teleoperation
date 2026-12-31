# cmake -B build && cmake --build build      ->  build/slave and build/master
cmake_minimum_required(VERSION 3.16)
project(tele_impedance CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # without optimisation the control loop is too slow for 1 kHz
endif()
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

# Only for the tests on the robot (test/robot_test_steps.md). CMake remembers the last value: always give the number.
set(PARTS 0 CACHE STRING "master: old parts, 127 = all, 0 = none")
set(FRICTION 0 CACHE STRING "slave: 1 = help against joint friction")
message(STATUS "PARTS=${PARTS} FRICTION=${FRICTION}")

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Franka REQUIRED)
find_package(Threads REQUIRED)

add_executable(slave slave.cpp examples_common.cpp)
target_compile_definitions(slave PRIVATE FRICTION=${FRICTION})
target_link_libraries(slave Franka::Franka Eigen3::Eigen Threads::Threads)

add_executable(master master.cpp)
target_compile_definitions(master PRIVATE PARTS=${PARTS})
# virtuoseAPI.so: library of Haption, copy it into this folder. "-l:" because its name does not start with "lib"
target_link_directories(master PRIVATE ${CMAKE_SOURCE_DIR})
target_link_libraries(master -l:virtuoseAPI.so Eigen3::Eigen Threads::Threads)
set_target_properties(master PROPERTIES BUILD_RPATH ${CMAKE_SOURCE_DIR})
