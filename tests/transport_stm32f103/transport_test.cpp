#include "communication/endpoint_setup.hpp"
#include "drivers/uart/zephyr_uart_dt.hpp"

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

using namespace robot::communication;

namespace {

constexpr uint32_t can_id = 0x123;
constexpr int timeout_ms = 250;
constinit robot::drivers::ZephyrCan can_driver{
    DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus)), robot::drivers::CanBackend::bxcan_irq};
#ifdef CONFIG_ROBOT_UART_DMA
__nocache constinit robot::drivers::UartDmaBuffers uart_dma{};
constexpr auto uart_dma_resources = ROBOT_UART_DMA_RESOURCES(DT_ALIAS(robot_uart), uart_dma);
constexpr auto uart_backend = UartBackend::async_dma;
constexpr auto uart_tx_outcome = TxOutcome::sent;
constexpr size_t uart_rx_depth = 16;
#else
constexpr robot::drivers::UartDmaResources uart_dma_resources{};
constexpr auto uart_backend = UartBackend::interrupt;
constexpr auto uart_tx_outcome = TxOutcome::fifo_submitted;
constexpr size_t uart_rx_depth = CONFIG_ROBOT_UART_RX_QUEUE_DEPTH;
#endif
constinit robot::drivers::ZephyrUart uart_driver{
    DEVICE_DT_GET(DT_ALIAS(robot_uart)), robot::drivers::UartPlatform::stm32, uart_dma_resources};
CanFrame can_rx[CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH];
UartChunk uart_rx[uart_rx_depth];
CAN_RX_REGISTER(can1, can_rx_route, can_id, 0x7ff, false, can_rx);
K_SEM_DEFINE(can_callback_ready, 0, 1);
CanFrame can_callback_frame;

void record_can_frame(const CanFrame &frame, void *user_data)
{
    if (!k_is_in_isr()) {
        *static_cast<CanFrame *>(user_data) = frame;
        k_sem_give(&can_callback_ready);
    }
}

CAN_RX_REGISTER_CALLBACK(can1, can_callback_route, can_id, 0x7ff, false, record_can_frame,
                         &can_callback_frame);
CAN_RX_REGISTER_DIRECT(can1, can_direct_route, can_id, 0x7ff, false);

struct DirectProbe {
    CanFrame frame{};
    atomic_t calls{};
    bool in_isr{};
};

void record_direct_frame(const CanFrame &frame, void *context)
{
    auto &probe = *static_cast<DirectProbe *>(context);
    probe.frame = frame;
    probe.in_isr = k_is_in_isr();
    atomic_inc(&probe.calls);
}
TxStorage<CanFrame> can_tx;
TxStorage<UartPayload> uart_tx;
CanEndpointStorage can_storage{can_driver, can_tx, CanBus::can1};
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
    DirectProbe probe;
    zassert_ok(can.bind_rx(can_direct_route, record_direct_frame, &probe));

    constexpr CanFrame frames[] = {
        {.id = can_id, .received_at_us = 0, .size = 0, .extended = false, .data = {}},
        {.id = can_id, .received_at_us = 0, .size = 8, .extended = false,
         .data = {0x00, 0xff, 0x55, 0xaa, 0x12, 0x34, 0x56, 0x78}},
    };

    const auto before = can.snapshot_stats();
    unsigned direct_calls = 0;
    for (const auto &sent : frames) {
        zassert_true(can.try_submit(sent).result == SubmitResult::accepted, "CAN TX submission failed");

        CanFrame received{};
        zassert_true(WAIT_FOR(can.try_receive(received, can_rx_route), timeout_ms * 1000, k_msleep(1)),
                     "CAN RX timed out for DLC %u", static_cast<unsigned>(sent.size));
        zassert_equal(received.id, sent.id, "CAN frame ID differs");
        zassert_equal(received.extended, sent.extended, "CAN frame format differs");
        zassert_equal(received.size, sent.size, "CAN payload length differs");
        zassert_mem_equal(received.data, sent.data, sent.size, "CAN payload differs");
        zassert_equal(atomic_get(&probe.calls), ++direct_calls);
        zassert_true(probe.in_isr);
        zassert_equal(probe.frame.session, received.session);
        zassert_equal(probe.frame.sequence, received.sequence);
        zassert_mem_equal(probe.frame.data, received.data, received.size);
        zassert_ok(k_sem_take(&can_callback_ready, K_MSEC(timeout_ms)), "CAN callback timed out");
        zassert_equal(can_callback_frame.session, received.session);
        zassert_equal(can_callback_frame.sequence, received.sequence);
        zassert_equal(can_callback_frame.size, received.size);
        zassert_mem_equal(can_callback_frame.data, received.data, received.size);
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
    can.unbind_rx(can_direct_route, &probe);
    zassert_ok(can.stop());
}

static void uart_pin_loopback(UartBackend backend, TxOutcome outcome)
{
    zassert_ok(serial.start(UartConfig{backend}), "Could not start USART2");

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

    TxCompletion completion{};
    zassert_true(WAIT_FOR(serial.try_take_completion(completion), timeout_ms * 1000, k_msleep(1)));
    zassert_equal(completion.outcome, outcome);
    const auto after = serial.snapshot_stats();
    zassert_equal(after.tx.failed, before.tx.failed, "USART2 TX reported an error");
    zassert_equal(after.rx_errors, before.rx_errors, "USART2 RX reported a line error");
    zassert_equal(after.rx_dropped_bytes, before.rx_dropped_bytes, "USART2 RX dropped bytes");
    zassert_equal(received, sizeof(sent), "USART2 RX timed out at %zu/%zu bytes. Check PA2-PA3.",
                  received, sizeof(sent));
    zassert_ok(serial.stop());
}

ZTEST(transport_stm32f103, test_uart_pin_loopback)
{
    uart_pin_loopback(uart_backend, uart_tx_outcome);
}

#ifdef CONFIG_ROBOT_UART_DMA
ZTEST(transport_stm32f103, test_uart_dma_abort_and_restart)
{
    const UartConfig config{UartBackend::async_dma};
    zassert_ok(serial.start(config));
    uint8_t bytes[uart_tx_capacity]{};
    const auto aborted = serial.try_submit(bytes, sizeof(bytes));
    zassert_equal(aborted.result, SubmitResult::accepted);
    UartChunk chunk{};
    zassert_true(WAIT_FOR(serial.try_receive(chunk), timeout_ms * 1000, k_msleep(1)));
    zassert_ok(serial.stop());

    TxCompletion completion{};
    zassert_true(serial.try_take_completion(completion));
    zassert_true(completion.ticket == aborted.ticket);
    zassert_not_equal(completion.submitted_at_us, 0);
    zassert_equal(completion.outcome, TxOutcome::cancelled);
    zassert_false(serial.try_take_completion(completion));

    zassert_ok(serial.start(config));
    constexpr uint8_t marker[]{0xca, 0xfe, 0x53};
    const auto reopened = serial.try_submit(marker, sizeof(marker));
    zassert_equal(reopened.result, SubmitResult::accepted);
    zassert_not_equal(reopened.ticket.session, aborted.ticket.session);
    zassert_true(WAIT_FOR(serial.try_take_completion(completion), timeout_ms * 1000, k_msleep(1)));
    zassert_true(completion.ticket == reopened.ticket);
    zassert_equal(completion.outcome, TxOutcome::sent);
    zassert_true(WAIT_FOR(serial.try_receive(chunk), timeout_ms * 1000, k_msleep(1)));
    zassert_equal(chunk.size, sizeof(marker));
    zassert_equal(chunk.session, reopened.ticket.session);
    zassert_mem_equal(chunk.data, marker, sizeof(marker));
    zassert_ok(serial.stop());
}
#endif

#ifdef ROBOT_TEST_CAN_BUS_OFF
namespace {

bool completion_for(TxTicket ticket, TxCompletion &completion)
{
    while (can.try_take_completion(completion)) {
        if (completion.ticket == ticket) {
            return true;
        }
    }
    return false;
}

} // namespace

ZTEST(transport_stm32f103, test_x_external_can_bus_off_recovery)
{
    zassert_ok(can.start({.recovery_interval_ms = 100, .recovery_attempts = 200}),
               "Could not start CAN1 in normal mode");
    constexpr CanFrame probe{.id = 0x456, .size = 1, .data = {0xb0}};
    const auto before = can.snapshot_stats();
    TxCompletion completion{};
    const auto baseline = can.try_submit(probe);
    zassert_equal(baseline.result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(completion_for(baseline.ticket, completion), 3000000, k_msleep(1)),
                 "No CAN peer acknowledged the baseline probe at 500 kbit/s");
    zassert_equal(completion.outcome, TxOutcome::sent);

    printk("BUS_OFF_INJECT: enable fault injection on CAN ID 0x456\n");
    const auto injection_deadline = k_uptime_get() + 30000;
    while (can.state() == EndpointState::running && k_uptime_get() < injection_deadline) {
        can.try_submit(probe);
        while (can.try_take_completion(completion)) {
        }
        k_msleep(10);
    }
    zassert_equal(can.state(), EndpointState::recovering, "CAN1 did not enter recovery");
    zassert_true(can.snapshot_stats().bus_off > before.bus_off, "No hardware bus-off event");
    zassert_equal(can.try_submit(probe).result, SubmitResult::unavailable);

    printk("BUS_OFF_RESTORE: disable fault injection and resume ACKs\n");
    const auto recovery_deadline = k_uptime_get() + 22000;
    int recovered;
    do {
        recovered = can.recover();
        if (recovered == -EAGAIN) {
            k_msleep(10);
        }
    } while (recovered == -EAGAIN && k_uptime_get() < recovery_deadline);
    zassert_ok(recovered, "CAN1 exhausted the recovery budget");
    zassert_equal(can.state(), EndpointState::running);
    zassert_equal(can.snapshot_stats().tx.recoveries, before.tx.recoveries + 1);

    auto post_recovery = probe;
    post_recovery.data[0] = 0xb1;
    const auto final = can.try_submit(post_recovery);
    zassert_equal(final.result, SubmitResult::accepted);
    zassert_not_equal(final.ticket.session, baseline.ticket.session);
    zassert_true(WAIT_FOR(completion_for(final.ticket, completion), 3000000, k_msleep(1)),
                 "No peer ACK for the post-recovery probe");
    zassert_equal(completion.outcome, TxOutcome::sent);

    printk("BUS_OFF_RX_CHECK: send standard CAN frame 0x123#A5\n");
    CanFrame received{};
    zassert_true(WAIT_FOR(can.try_receive(received, can_rx_route) && received.size == 1 &&
                              received.data[0] == 0xa5,
                          5000000, k_msleep(1)), "No external RX after CAN recovery");
    zassert_equal(received.session, final.ticket.session);
    printk("CAN bus-off events=%u recoveries=%u\n", can.snapshot_stats().bus_off - before.bus_off,
           can.snapshot_stats().tx.recoveries - before.tx.recoveries);
    zassert_ok(can.stop());
}
#endif

ZTEST(transport_stm32f103, test_zz_service_stack_watermark)
{
    k_tid_t service = nullptr;
    k_thread_foreach([](const k_thread *thread, void *context) {
        const char *name = k_thread_name_get(const_cast<k_thread *>(thread));
        if (name != nullptr && strcmp(name, "transport_service") == 0) {
            *static_cast<k_tid_t *>(context) = const_cast<k_thread *>(thread);
        }
    }, &service);
    zassert_not_null(service);

    size_t unused = 0;
    zassert_ok(k_thread_stack_space_get(service, &unused));
    const size_t capacity = service->stack_info.size;
    zassert_true(unused <= capacity);
    printk("transport_service stack used=%zu capacity=%zu unused=%zu bytes\n",
           capacity - unused, capacity, unused);
    zassert_true(unused > 0 && unused < capacity);
}

ZTEST_SUITE(transport_stm32f103, nullptr, setup, nullptr, nullptr, nullptr);
