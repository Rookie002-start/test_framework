target_sources(app PRIVATE
    endpoint_storage.cpp
    service.cpp
    can/classic_can.cpp
    uart/uart_stream.cpp
)

zephyr_linker_sources(ROM_SECTIONS can/registrations.ld)
zephyr_iterable_section(NAME robot_can1_rx GROUP RODATA_REGION)
zephyr_iterable_section(NAME robot_can2_rx GROUP RODATA_REGION)
