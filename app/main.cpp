#include "communication/endpoint_setup.hpp"
#include "drivers/can/zephyr_can.hpp"
#include "drivers/uart/zephyr_uart.hpp"

#include <zephyr/device.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(robot);

int main()
{
#if DT_HAS_CHOSEN(zephyr_canbus)
    static constinit robot::drivers::ZephyrCan can{DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus))};
    const int can_status = robot::communication::start_can(can, {0, 0, false});
    if (can_status != 0) {
        LOG_ERR("CAN startup failed: %d", can_status);
    }
#endif
#if DT_NODE_HAS_STATUS(DT_ALIAS(robot_uart), okay)
    static constinit robot::drivers::ZephyrUart uart{DEVICE_DT_GET(DT_ALIAS(robot_uart))};
    const int uart_status = robot::communication::start_uart(uart);
    if (uart_status != 0) {
        LOG_ERR("UART startup failed: %d", uart_status);
    }
#endif

    return 0;
}
