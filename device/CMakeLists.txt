if(CONFIG_ROBOT_M3508)
    target_sources(app PRIVATE motor/dji/protocol/c620.cpp
                               motor/dji/m3508/m3508.cpp
                               motor/dji/c620_current_group.cpp)
endif()

if(CONFIG_ROBOT_REFEREE)
    target_sources(app PRIVATE referee/protocol/serial_2026.cpp referee/referee.cpp)
endif()
