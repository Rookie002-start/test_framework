#include "communication/endpoint_setup.hpp"
#include "communication/transport.hpp"
#include "drivers/can/zephyr_can.hpp"
#include "drivers/uart/zephyr_uart.hpp"

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

using namespace robot::communication;

namespace {

constexpr uint32_t can_id = 0x123;
constexpr int timeout_ms = 250;

} // namespace

ZTEST(transport_stm32f103, test_can_internal_loopback)
{
    static constinit robot::drivers::ZephyrCan can{DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus))};
    zassert_ok(start_can(can, {can_id, 0x7ff, false}, true), "Could not start CAN1 in loopback");

    constexpr CanFrame frames[] = {
        {.id = can_id, .received_at_us = 0, .size = 0, .extended = false, .data = {}},
        {.id = can_id, .received_at_us = 0, .size = 8, .extended = false,
         .data = {0x00, 0xff, 0x55, 0xaa, 0x12, 0x34, 0x56, 0x78}},
    };

    const auto before = can_stats();
    for (const auto &sent : frames) {
        zassert_true(try_send_can(sent) == SubmitResult::accepted, "CAN TX submission failed");

        CanFrame received{};
        zassert_true(WAIT_FOR(try_receive_can(received), timeout_ms * 1000, k_msleep(1)),
                     "CAN RX timed out for DLC %u", static_cast<unsigned>(sent.size));
        zassert_equal(received.id, sent.id, "CAN frame ID differs");
        zassert_equal(received.extended, sent.extended, "CAN frame format differs");
        zassert_equal(received.size, sent.size, "CAN payload length differs");
        zassert_mem_equal(received.data, sent.data, sent.size, "CAN payload differs");
    }

    zassert_true(WAIT_FOR(can_stats().tx_completed - before.tx_completed == ARRAY_SIZE(frames),
                          timeout_ms * 1000, k_msleep(1)), "CAN TX completion timed out");
    const auto after = can_stats();
    zassert_equal(after.tx_failed, before.tx_failed, "CAN TX reported an error");
    zassert_equal(after.rx_dropped, before.rx_dropped, "CAN RX dropped a frame");
}

ZTEST(transport_stm32f103, test_uart_pin_loopback)
{
    static constinit robot::drivers::ZephyrUart uart{DEVICE_DT_GET(DT_ALIAS(robot_uart))};
    zassert_ok(start_uart(uart), "Could not start USART2");

    uint8_t sent[uart_tx_capacity];
    for (size_t index = 0; index < sizeof(sent); ++index) {
        sent[index] = static_cast<uint8_t>(index * 37);
    }

    const auto before = uart_stats();
    zassert_true(try_send_uart(sent, sizeof(sent)) == SubmitResult::accepted,
                 "USART2 TX submission failed");

    size_t received = 0;
    UartChunk chunk{};
    const auto deadline = k_uptime_get() + timeout_ms;
    while (received < sizeof(sent) && k_uptime_get() < deadline) {
        if (!try_receive_uart(chunk)) {
            k_msleep(1);
            continue;
        }

        zassert_true(chunk.size > 0 && chunk.size <= sizeof(sent) - received,
                     "Invalid USART2 RX length at byte %zu", received);
        zassert_mem_equal(chunk.data, sent + received, chunk.size,
                         "USART2 RX data differs at chunk offset %zu", received);
        received += chunk.size;
    }

    const auto after = uart_stats();
    zassert_equal(after.tx_fifo_submitted - before.tx_fifo_submitted, 1,
                  "USART2 TX did not submit the entire buffer");
    zassert_equal(after.tx_failed, before.tx_failed, "USART2 TX reported an error");
    zassert_equal(after.rx_errors, before.rx_errors, "USART2 RX reported a line error");
    zassert_equal(after.rx_dropped_bytes, before.rx_dropped_bytes, "USART2 RX dropped bytes");
    zassert_equal(received, sizeof(sent), "USART2 RX timed out at %zu/%zu bytes. Check PA2-PA3.",
                  received, sizeof(sent));
}

ZTEST_SUITE(transport_stm32f103, nullptr, nullptr, nullptr, nullptr, nullptr);
