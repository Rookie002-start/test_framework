cmake_minimum_required(VERSION 3.20.0)
set(KCONFIG_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../Kconfig")
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(robot_transport_tests)

target_include_directories(app PRIVATE ../..)
target_sources(app PRIVATE transport_test.cpp)
add_subdirectory(../../drivers drivers)
add_subdirectory(../../communication communication)
