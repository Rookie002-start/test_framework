#include "communication/endpoint_setup.hpp"

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

using namespace robot::communication;

namespace {

constexpr uint32_t can_id = 0x123;
constexpr int timeout_ms = 250;
constinit robot::drivers::ZephyrCan can_driver{
    DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus)), robot::drivers::CanBackend::bxcan_irq};
constinit robot::drivers::ZephyrUart uart_driver{
    DEVICE_DT_GET(DT_ALIAS(robot_uart)), robot::drivers::UartBackend::direct_irq};
CanFrame can_rx[CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH];
UartChunk uart_rx[CONFIG_ROBOT_UART_RX_QUEUE_DEPTH];
CanRxRoute routes[]{{{can_id, 0x7ff, false}, can_rx}};
TxStorage<CanFrame> can_tx;
TxStorage<UartPayload> uart_tx;
CanEndpointStorage can_storage{can_driver, can_tx, routes};
UartEndpointStorage uart_storage{uart_driver, uart_tx, uart_rx};
CanEndpoint can{can_storage};
UartEndpoint serial{uart_storage};

void *setup()
{
    static const ServiceEndpoint endpoints[]{can, serial};
    zassert_ok(start_service(endpoints));
    return nullptr;
}

} // namespace

ZTEST(transport_stm32f103, test_can_internal_loopback)
{
    zassert_ok(can.start({.loopback = true}), "Could not start CAN1 in loopback");

    constexpr CanFrame frames[] = {
        {.id = can_id, .received_at_us = 0, .size = 0, .extended = false, .data = {}},
        {.id = can_id, .received_at_us = 0, .size = 8, .extended = false,
         .data = {0x00, 0xff, 0x55, 0xaa, 0x12, 0x34, 0x56, 0x78}},
    };

    const auto before = can.snapshot_stats();
    for (const auto &sent : frames) {
        zassert_true(can.try_submit(sent).result == SubmitResult::accepted, "CAN TX submission failed");

        CanFrame received{};
        zassert_true(WAIT_FOR(can.try_receive(received), timeout_ms * 1000, k_msleep(1)),
                     "CAN RX timed out for DLC %u", static_cast<unsigned>(sent.size));
        zassert_equal(received.id, sent.id, "CAN frame ID differs");
        zassert_equal(received.extended, sent.extended, "CAN frame format differs");
        zassert_equal(received.size, sent.size, "CAN payload length differs");
        zassert_mem_equal(received.data, sent.data, sent.size, "CAN payload differs");
    }

    zassert_true(WAIT_FOR(can.snapshot_stats().tx.sent - before.tx.sent == ARRAY_SIZE(frames),
                          timeout_ms * 1000, k_msleep(1)), "CAN TX completion timed out");
    const auto after = can.snapshot_stats();
    zassert_equal(after.tx.failed, before.tx.failed, "CAN TX reported an error");
    zassert_equal(after.rx_dropped, before.rx_dropped, "CAN RX dropped a frame");
    TxCompletion completion{};
    for (size_t i = 0; i < ARRAY_SIZE(frames); ++i) {
        zassert_true(can.try_take_completion(completion));
        zassert_equal(completion.outcome, TxOutcome::sent);
    }
    zassert_ok(can.stop());
}

ZTEST(transport_stm32f103, test_uart_pin_loopback)
{
    zassert_ok(serial.start(), "Could not start USART2");

    uint8_t sent[uart_tx_capacity];
    for (size_t index = 0; index < sizeof(sent); ++index) {
        sent[index] = static_cast<uint8_t>(index * 37);
    }

    const auto before = serial.snapshot_stats();
    zassert_true(serial.try_submit(sent, sizeof(sent)).result == SubmitResult::accepted,
                 "USART2 TX submission failed");

    size_t received = 0;
    UartChunk chunk{};
    const auto deadline = k_uptime_get() + timeout_ms;
    while (received < sizeof(sent) && k_uptime_get() < deadline) {
        if (!serial.try_receive(chunk)) {
            k_msleep(1);
            continue;
        }

        zassert_true(chunk.size > 0 && chunk.size <= sizeof(sent) - received,
                     "Invalid USART2 RX length at byte %zu", received);
        zassert_mem_equal(chunk.data, sent + received, chunk.size,
                         "USART2 RX data differs at chunk offset %zu", received);
        received += chunk.size;
    }

    const auto after = serial.snapshot_stats();
    zassert_equal(after.tx.fifo_submitted - before.tx.fifo_submitted, 1,
                  "USART2 TX did not submit the entire buffer");
    zassert_equal(after.tx.failed, before.tx.failed, "USART2 TX reported an error");
    zassert_equal(after.rx_errors, before.rx_errors, "USART2 RX reported a line error");
    zassert_equal(after.rx_dropped_bytes, before.rx_dropped_bytes, "USART2 RX dropped bytes");
    zassert_equal(received, sizeof(sent), "USART2 RX timed out at %zu/%zu bytes. Check PA2-PA3.",
                  received, sizeof(sent));
    TxCompletion completion{};
    zassert_true(serial.try_take_completion(completion));
    zassert_equal(completion.outcome, TxOutcome::fifo_submitted);
    zassert_ok(serial.stop());
}

ZTEST_SUITE(transport_stm32f103, nullptr, setup, nullptr, nullptr, nullptr);
