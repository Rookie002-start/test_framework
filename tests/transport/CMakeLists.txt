cmake_minimum_required(VERSION 3.20.0)
set(KCONFIG_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../Kconfig")
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(robot_transport_tests)

target_include_directories(app PRIVATE ../..)
if(ROBOT_TEST_MANAGED)
    target_sources(app PRIVATE managed_service_test.cpp)
else()
    target_sources(app PRIVATE transport_test.cpp can_rx_extended.cpp)
endif()
if(CONFIG_ROBOT_M3508 AND CONFIG_ROBOT_REFEREE)
    add_subdirectory(../../device device)
else()
    target_sources(app PRIVATE ../../device/motor/dji/protocol/c620.cpp
                               ../../device/motor/dji/m3508/m3508.cpp
                               ../../device/motor/dji/c620_current_group.cpp
                               ../../device/referee/protocol/serial_2026.cpp
                               ../../device/referee/referee.cpp)
endif()
if(CONFIG_ROBOT_UART_DMA)
    target_compile_definitions(app PRIVATE ROBOT_TEST_UART_ASYNC_EMULATOR=1)
endif()
add_subdirectory(../../drivers drivers)
add_subdirectory(../../communication communication)
