#include "communication/endpoint_setup.hpp"

#include <zephyr/device.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(robot);

using namespace robot::communication;
using robot::drivers::CanBackend;
using robot::drivers::UartBackend;

#define ROBOT_HAS_CAN DT_NODE_HAS_STATUS(DT_CHOSEN(zephyr_canbus), okay)
#define ROBOT_HAS_UART DT_NODE_HAS_STATUS(DT_ALIAS(robot_uart), okay)

namespace {

#if ROBOT_HAS_CAN
constinit robot::drivers::ZephyrCan can_driver{
    DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus)), CanBackend::bxcan_irq};
CanFrame can_rx[CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH];
CanRxRoute can_routes[]{{{0, 0, false}, can_rx}};
TxStorage<CanFrame> can_tx;
CanEndpointStorage can_storage{can_driver, can_tx, can_routes};
CanEndpoint can{can_storage};
#endif

#if ROBOT_HAS_UART
constinit robot::drivers::ZephyrUart uart_driver{
    DEVICE_DT_GET(DT_ALIAS(robot_uart)), UartBackend::direct_irq};
UartChunk uart_rx[CONFIG_ROBOT_UART_RX_QUEUE_DEPTH];
TxStorage<UartPayload> uart_tx;
UartEndpointStorage uart_storage{uart_driver, uart_tx, uart_rx};
UartEndpoint uart{uart_storage};
#endif

} // namespace

int main()
{
#if ROBOT_HAS_CAN
    const int can_status = can.start();
    if (can_status != 0) {
        LOG_ERR("CAN startup failed: %d", can_status);
    }
#endif
#if ROBOT_HAS_UART
    const int uart_status = uart.start();
    if (uart_status != 0) {
        LOG_ERR("UART startup failed: %d", uart_status);
    }
#endif

#if ROBOT_HAS_CAN || ROBOT_HAS_UART
    static const ServiceEndpoint endpoints[]{
#if ROBOT_HAS_CAN
        can,
#endif
#if ROBOT_HAS_UART
        uart,
#endif
    };
    const int service_status = start_service(endpoints);
    if (service_status != 0) {
        LOG_ERR("Transport service startup failed: %d", service_status);
        return service_status;
    }
    for (;;) {
        TxCompletion completion{};
#if ROBOT_HAS_CAN
        if (can.state() == EndpointState::recovering) {
            const int status = can.recover();
            if (status != 0 && status != -EAGAIN) {
                LOG_ERR("CAN recovery failed: %d", status);
            }
        }
        while (can.try_take_completion(completion)) {
            if (completion.outcome == TxOutcome::failed) {
                LOG_WRN("CAN TX failed: %d", completion.backend_status);
            }
        }
#endif
#if ROBOT_HAS_UART
        if (uart.state() == EndpointState::recovering) {
            const int status = uart.recover();
            if (status != 0 && status != -EAGAIN) {
                LOG_ERR("UART recovery failed: %d", status);
            }
        }
        while (uart.try_take_completion(completion)) {
            if (completion.outcome == TxOutcome::failed || completion.outcome == TxOutcome::unknown) {
                LOG_WRN("UART TX ended with backend status %d", completion.backend_status);
            }
        }
#endif
        k_msleep(10);
    }
#endif
    return 0;
}
