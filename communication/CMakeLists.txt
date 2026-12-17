if(CONFIG_ROBOT_CAN OR CONFIG_ROBOT_UART)
    target_sources(app PRIVATE endpoint_storage.cpp service.cpp tx_completion_dispatcher.cpp)
endif()

if(CONFIG_ROBOT_CAN)
    target_sources(app PRIVATE can/classic_can.cpp)
    zephyr_linker_sources(ROM_SECTIONS can/registrations.ld)
    zephyr_iterable_section(NAME robot_can1_rx GROUP RODATA_REGION)
    zephyr_iterable_section(NAME robot_can2_rx GROUP RODATA_REGION)
endif()

target_sources_ifdef(CONFIG_ROBOT_UART app PRIVATE uart/uart_stream.cpp)
