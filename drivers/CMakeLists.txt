if(CONFIG_ROBOT_CAN OR CONFIG_ROBOT_UART)
    target_sources(app PRIVATE device_claim.cpp)
endif()

target_sources_ifdef(CONFIG_ROBOT_CAN app PRIVATE can/zephyr_can.cpp)
target_sources_ifdef(CONFIG_ROBOT_UART app PRIVATE uart/zephyr_uart.cpp)
target_sources_ifdef(CONFIG_ROBOT_UART_INTERRUPT app PRIVATE uart/zephyr_uart_irq.cpp)
target_sources_ifdef(CONFIG_ROBOT_UART_DMA app PRIVATE uart/zephyr_uart_async.cpp)
