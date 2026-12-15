#pragma once

#include <zephyr/device.h>
#include <zephyr/devicetree/dma.h>

#define ROBOT_UART_DMA_CONTROLLER(node_id, direction)                                            \
    COND_CODE_1(DT_DMAS_HAS_NAME(node_id, direction),                                              \
                (DEVICE_DT_GET_OR_NULL(DT_DMAS_CTLR_BY_NAME(node_id, direction))), (nullptr))

#define ROBOT_UART_DMA_RESOURCES(node_id, storage)                                                \
    robot::drivers::UartDmaResources{                                                             \
        ROBOT_UART_DMA_CONTROLLER(node_id, tx), ROBOT_UART_DMA_CONTROLLER(node_id, rx),           \
        &(storage), DT_REG_ADDR(node_id)}
