target_sources(app PRIVATE manager/device_manager.cpp)
zephyr_linker_sources(ROM_SECTIONS manager/registrations.ld)
zephyr_iterable_section(NAME robot_device GROUP RODATA_REGION)

if(CONFIG_ROBOT_M3508)
    target_sources(app PRIVATE motor/dji/protocol/c620.cpp
                               motor/dji/m3508/m3508.cpp
                               motor/dji/m3508/m3508_device.cpp
                               motor/dji/c620_current_group.cpp)
endif()

if(CONFIG_ROBOT_REFEREE)
    target_sources(app PRIVATE referee/protocol/serial_2026.cpp referee/referee.cpp
                               referee/referee_device.cpp)
endif()
