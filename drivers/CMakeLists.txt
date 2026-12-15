target_sources(app PRIVATE
    device_claim.cpp
    can/zephyr_can.cpp
    uart/zephyr_uart.cpp
)
target_sources_ifdef(CONFIG_UART_INTERRUPT_DRIVEN app PRIVATE uart/zephyr_uart_irq.cpp)
target_sources_ifdef(CONFIG_UART_ASYNC_API app PRIVATE uart/zephyr_uart_async.cpp)
