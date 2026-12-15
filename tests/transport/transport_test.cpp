#include "communication/endpoint_setup.hpp"
#include "communication/transport.hpp"
#include "drivers/can/zephyr_can.hpp"
#include "drivers/uart/zephyr_uart.hpp"

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/ztest.h>

using namespace robot::communication;

namespace {

constexpr const device *uart = DEVICE_DT_GET(DT_NODELABEL(transport_uart));

void *start_transports()
{
    static constinit robot::drivers::ZephyrCan can_driver{DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus))};
    static constinit robot::drivers::ZephyrUart uart_driver{uart};
    zassert_ok(start_can(can_driver, {0x123, 0x7ff, false}, true));
    zassert_ok(start_uart(uart_driver));
    return nullptr;
}

} // namespace

ZTEST(transport, test_can_frame_boundaries_and_filter)
{
    const auto completed_before = can_stats().tx_completed;
    CanFrame tx{.id = 0x123, .received_at_us = 0, .size = 3, .extended = false,
                .data = {0x12, 0x34, 0x56}};
    zassert_true(try_send_can(tx) == SubmitResult::accepted);
    k_sleep(K_MSEC(10));
    CanFrame rx{};
    zassert_true(try_receive_can(rx));
    zassert_equal(rx.id, tx.id);
    zassert_equal(rx.size, tx.size);
    zassert_mem_equal(rx.data, tx.data, tx.size);

    tx.id = 0x124;
    zassert_true(try_send_can(tx) == SubmitResult::accepted);
    k_sleep(K_MSEC(10));
    zassert_false(try_receive_can(rx));
    zassert_equal(can_stats().tx_completed - completed_before, 2);
    tx.size = 9;
    zassert_true(try_send_can(tx) == SubmitResult::invalid);
}

ZTEST(transport, test_can_overflow_preserves_queued_frame_order)
{
    const auto dropped_before = can_stats().rx_dropped;
    constexpr int depth = CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH;
    CanFrame tx{.id = 0x123, .received_at_us = 0, .size = 1, .extended = false, .data = {}};

    for (int index = 0; index <= depth; ++index) {
        tx.data[0] = static_cast<uint8_t>(index);
        zassert_true(try_send_can(tx) == SubmitResult::accepted);
        k_sleep(K_MSEC(10));
    }

    CanFrame rx{};
    for (int index = 0; index < depth; ++index) {
        zassert_true(try_receive_can(rx));
        zassert_equal(rx.data[0], static_cast<uint8_t>(index));
    }
    zassert_false(try_receive_can(rx));
    zassert_equal(can_stats().rx_dropped - dropped_before, 1);

    zassert_true(try_send_can(tx) == SubmitResult::accepted);
    k_sleep(K_MSEC(10));
    zassert_true(try_receive_can(rx));
    zassert_equal(rx.data[0], tx.data[0]);
    zassert_false(try_receive_can(rx));
}

ZTEST(transport, test_uart_send_copies_and_fills_multiple_fifo_chunks)
{
    uint8_t tx[113];
    uint8_t expected[sizeof(tx)];
    for (size_t offset = 0; offset < sizeof(tx); ++offset) {
        tx[offset] = static_cast<uint8_t>(offset);
    }
    memcpy(expected, tx, sizeof(tx));
    zassert_true(try_send_uart(tx, sizeof(tx)) == SubmitResult::accepted);
    memset(tx, 0, sizeof(tx));
    k_sleep(K_MSEC(10));
    zassert_equal(uart_emul_get_tx_data(uart, tx, sizeof(tx)), sizeof(tx));
    zassert_mem_equal(tx, expected, sizeof(tx));
    zassert_equal(uart_stats().tx_fifo_submitted, 1);
    zassert_equal(uart_stats().tx_failed, 0);
}

ZTEST(transport, test_uart_overflow_marks_next_admitted_chunk)
{
    UartChunk chunk{};
    constexpr auto queue_bytes = CONFIG_ROBOT_UART_RX_QUEUE_DEPTH * sizeof(chunk.data);
    uint8_t burst[queue_bytes + sizeof(chunk.data)]{};
    const auto dropped_before = uart_stats().rx_dropped_bytes;
    zassert_equal(uart_emul_put_rx_data(uart, burst, sizeof(burst)), sizeof(burst));
    k_sleep(K_MSEC(10));

    zassert_true(try_receive_uart(chunk));
    const auto initial_generation = chunk.generation;
    size_t bytes = chunk.size;
    while (try_receive_uart(chunk)) {
        zassert_equal(chunk.generation, initial_generation);
        bytes += chunk.size;
    }
    zassert_equal(bytes, queue_bytes);
    zassert_equal(uart_stats().rx_dropped_bytes - dropped_before, sizeof(burst) - bytes);

    const uint8_t marker = 0x5a;
    zassert_equal(uart_emul_put_rx_data(uart, &marker, 1), 1);
    k_sleep(K_MSEC(10));
    zassert_true(try_receive_uart(chunk));
    zassert_not_equal(chunk.generation, initial_generation);
    zassert_equal(chunk.size, 1);
    zassert_equal(chunk.data[0], marker);
}

ZTEST_SUITE(transport, nullptr, start_transports, nullptr, nullptr, nullptr);
