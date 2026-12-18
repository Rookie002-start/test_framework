cmake_minimum_required(VERSION 3.20)
project(robot_protocol_tests LANGUAGES CXX)

enable_testing()
find_package(Threads REQUIRED)
set(robot_root "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(robot_protocol_tests
    protocol_test.cpp
    ${robot_root}/device/motor/dji/protocol/c620.cpp
    ${robot_root}/device/motor/dji/m3508/m3508.cpp
    ${robot_root}/device/motor/dji/m2006/m2006.cpp
    ${robot_root}/device/motor/dm/protocol/mit.cpp
    ${robot_root}/device/motor/dm/dm.cpp
    ${robot_root}/device/referee/protocol/serial_2026.cpp
    ${robot_root}/device/referee/referee.cpp
)
target_compile_features(robot_protocol_tests PRIVATE cxx_std_20)
target_include_directories(robot_protocol_tests PRIVATE "${robot_root}")
target_link_libraries(robot_protocol_tests PRIVATE Threads::Threads)
foreach(suite IN ITEMS can uart state motors)
    add_test(NAME ${suite} COMMAND robot_protocol_tests ${suite})
endforeach()
