#include "communication/endpoint_setup.hpp"
#include "device/motor/dji/c620_current_group.hpp"
#include "device/motor/dji/m3508/m3508.hpp"
#include "device/referee/referee.hpp"

#if defined(CONFIG_ROBOT_M3508) && defined(CONFIG_ROBOT_REFEREE)
#include "device/manager/device_manager.hpp"
#include "device/manager/device_registry.hpp"
#include "device/motor/dji/protocol/c620.hpp"
#include "runtime/device_runtime.hpp"
#endif

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/ztest.h>
#include <zephyr/sys/util.h>

using namespace robot::communication;

bool read_extended_can1(CanEndpoint &endpoint, CanFrame &frame);

namespace {

constexpr const device *uart2 = DEVICE_DT_GET(DT_NODELABEL(transport_uart2));
constexpr const device *can_device = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
constexpr const device *can2_device = DEVICE_DT_GET(DT_NODELABEL(transport_can2));
using robot::drivers::CanBackend;
using robot::drivers::UartPlatform;

constinit robot::drivers::ZephyrCan can_driver{can_device, CanBackend::cooperative_loopback};
constinit robot::drivers::ZephyrCan can2_driver{can2_device, CanBackend::cooperative_loopback};
constinit robot::drivers::ZephyrUart uart2_driver{uart2, UartPlatform::cooperative_emulator};
CanFrame can_rx[CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH];
CanFrame can2_rx[2];
CAN_RX_REGISTER(can1, can1_rx, 0x123, 0x7ff, false, can_rx);
CAN_RX_REGISTER(can1, motor_feedback, 0x201, 0x7ff, false);
CAN_RX_REGISTER(can1, motor_command, 0x200, 0x7ff, false);
CAN_RX_REGISTER(can2, can2_fifo, 0x120, 0x7f0, false, can2_rx);
CAN_RX_REGISTER(can2, can2_latest, 0x123, 0x7ff, false);
UartChunk serial2_rx[2];
TxStorage<CanFrame> can_tx;
TxStorage<CanFrame> can2_tx;
TxStorage<UartPayload> serial2_tx;
CanEndpointStorage can_storage{can_driver, can_tx, CanBus::can1};
CanEndpointStorage can2_storage{can2_driver, can2_tx, CanBus::can2};
UartEndpointStorage serial2_storage{uart2_driver, serial2_tx, serial2_rx};
CanEndpoint can{can_storage};
CanEndpoint can2{can2_storage};
UartEndpoint serial2{serial2_storage};

#ifdef CONFIG_ROBOT_UART_INTERRUPT
constexpr const device *uart = DEVICE_DT_GET(DT_NODELABEL(transport_uart));
constinit robot::drivers::ZephyrUart uart_driver{uart, UartPlatform::cooperative_emulator};
UartChunk serial_rx[CONFIG_ROBOT_UART_RX_QUEUE_DEPTH];
TxStorage<UartPayload> serial_tx;
UartEndpointStorage serial_storage{uart_driver, serial_tx, serial_rx};
UartEndpoint serial{serial_storage};
#endif

#ifdef CONFIG_ROBOT_UART_DMA
constexpr const device *uart_async = DEVICE_DT_GET(DT_NODELABEL(transport_uart_async));
constinit robot::drivers::UartDmaBuffers async_buffers{};
constinit robot::drivers::ZephyrUart async_driver{
    uart_async, UartPlatform::cooperative_emulator, {.buffers = &async_buffers}};
UartChunk async_rx[8];
TxStorage<UartPayload> async_tx;
UartEndpointStorage async_storage{async_driver, async_tx, async_rx};
UartEndpoint async_serial{async_storage};
#endif

K_SEM_DEFINE(callback_exact_ready, 0, 1);
K_SEM_DEFINE(callback_masked_ready, 0, 1);
K_SEM_DEFINE(callback_extended_ready, 0, 1);
K_SEM_DEFINE(callback_paused, 0, 1);
K_SEM_DEFINE(callback_release, 0, 1);

struct CallbackProbe {
    k_sem &ready;
    CanFrame frame{};
    k_tid_t thread{};
    bool in_isr{};
};

CallbackProbe callback_exact{callback_exact_ready};
CallbackProbe callback_masked{callback_masked_ready};
CallbackProbe callback_extended{callback_extended_ready};

void record_frame(const CanFrame &frame, void *user_data)
{
    auto &probe = *static_cast<CallbackProbe *>(user_data);
    probe.in_isr = k_is_in_isr();
    k_msleep(1);
    probe.frame = frame;
    probe.thread = k_current_get();
    k_sem_give(&probe.ready);
}

struct BlockingCallback {
    CanEndpoint &endpoint;
    atomic_t calls{};
    int stop_status{};
};

BlockingCallback blocking_callback{can2};

void pause_first_callback(const CanFrame &, void *user_data)
{
    auto &probe = *static_cast<BlockingCallback *>(user_data);
    if (atomic_inc(&probe.calls) == 0) {
        probe.stop_status = probe.endpoint.stop();
        k_sem_give(&callback_paused);
        k_sem_take(&callback_release, K_FOREVER);
    }
}

CAN_RX_REGISTER(can2, callback_latest, 0x128, 0x7ff, false);
CAN_RX_REGISTER_CALLBACK(can2, exact_callback, 0x128, 0x7ff, false, record_frame, &callback_exact);
CAN_RX_REGISTER_CALLBACK(can2, masked_callback, 0x128, 0x7fe, false, record_frame, &callback_masked);
CAN_RX_REGISTER_CALLBACK(can2, extended_callback, 0x128, 0x1fffffff, true, record_frame,
                         &callback_extended);
CAN_RX_REGISTER_CALLBACK(can2, paused_callback, 0x12c, 0x7ff, false, pause_first_callback,
                         &blocking_callback);
CAN_RX_REGISTER_DIRECT(can2, direct_callback, 0x12c, 0x7ff, false);

void count_direct(const CanFrame &, void *context)
{
    atomic_inc(static_cast<atomic_t *>(context));
}

void send_can2(const CanFrame &frame)
{
    zassert_equal(can2.try_submit(frame).result, SubmitResult::accepted);
    TxCompletion completion{};
    zassert_true(WAIT_FOR(can2.try_take_completion(completion), 100000, k_msleep(1)));
    zassert_equal(completion.outcome, TxOutcome::sent);
}

constexpr unsigned requests_per_producer = 24;
K_THREAD_STACK_ARRAY_DEFINE(producer_stacks, 2, 1024);
k_thread producers[2];

void submit_frames(void *, void *, void *)
{
    // Use an ID that won't fill the receive test route.
    const CanFrame frame{.id = 0x124, .size = 1, .data = {0x21}};
    for (unsigned i = 0; i < requests_per_producer; ++i) {
        while (can.try_submit(frame).result == SubmitResult::busy) {
            k_msleep(1);
        }
    }
}

void *start_transports()
{
    zassert_ok(can.start({.loopback = true}));
    zassert_ok(can2.start({.loopback = true}));
#ifdef CONFIG_ROBOT_UART_INTERRUPT
    zassert_ok(serial.start(UartConfig{UartBackend::interrupt}));
    zassert_ok(serial2.start(UartConfig{UartBackend::interrupt}));
    static const ServiceEndpoint endpoints[]{can, can2, serial, serial2};
#else
    zassert_ok(async_serial.start(UartConfig{UartBackend::async_dma}));
    static const ServiceEndpoint endpoints[]{can, can2, async_serial};
#endif
    zassert_ok(start_service(endpoints));
    return nullptr;
}

void drain_completions(void *)
{
    TxCompletion completion{};
    while (can.try_take_completion(completion)) {}
    while (can2.try_take_completion(completion)) {}
#ifdef CONFIG_ROBOT_UART_INTERRUPT
    while (serial.try_take_completion(completion)) {}
    while (serial2.try_take_completion(completion)) {}
#else
    while (async_serial.try_take_completion(completion)) {}
#endif
}

} // namespace

#if defined(CONFIG_ROBOT_M3508) && defined(CONFIG_ROBOT_REFEREE)
namespace {

using robot::device::DeviceContext;
using robot::device::DeviceState;

char stop_order[8];
size_t stop_count;

class LifecycleProbe final : public robot::device::IDevice {
public:
    explicit LifecycleProbe(char id) : id_(id) {}

    int init(const DeviceContext &) override
    {
        ++init_count;
        state_ = init_status == 0 ? DeviceState::initialized : DeviceState::error;
        return init_status;
    }

    int start() override
    {
        ++start_count;
        state_ = start_status == 0 ? DeviceState::started : DeviceState::error;
        return start_status;
    }

    int stop() override
    {
        zassert_true(stop_count < sizeof(stop_order));
        stop_order[stop_count++] = id_;
        if (stop_status == 0) {
            state_ = DeviceState::stopped;
        }
        return stop_status;
    }

    DeviceState state() const override { return state_; }

    int init_status{};
    int start_status{};
    int stop_status{};
    unsigned init_count{};
    unsigned start_count{};
    DeviceState state_{DeviceState::uninitialized};

private:
    const char id_;
};

LifecycleProbe first{'a'}, second{'b'}, last{'z'};
ROBOT_DEVICE_REGISTER(a_probe, first);
ROBOT_DEVICE_REGISTER(b_probe, second);
ROBOT_DEVICE_REGISTER(z_probe, last);

} // namespace

ZTEST(transport, test_device_manager_lifecycle)
{
    using namespace robot::device;
    using namespace robot::device::motor::dji;

    DeviceManager devices;
    static const robot::runtime::DeviceRuntime runtime{K_PRIO_PREEMPT(3)};
    const DeviceContext context{&can, &serial, &runtime};
    const auto *motor = devices.find("m3508");
    const auto *ref = devices.find("referee");
    zassert_not_null(motor);
    zassert_not_null(ref);
    zassert_is_null(devices.find("absent"));
    zassert_equal(devices.start_all().status, -EPERM);

    const auto init_error = devices.init_all({&can, nullptr, &runtime});
    zassert_equal(init_error.status, -ENODEV);
    zassert_str_equal(init_error.name, "referee");
    zassert_equal(motor->state(), DeviceState::initialized);
    zassert_equal(ref->state(), DeviceState::error);
    zassert_ok(devices.init_all(context).status);
    zassert_ok(devices.init_all(context).status);
    zassert_equal(first.init_count, 1);
    zassert_equal(ref->state(), DeviceState::initialized);

    last.start_status = -EIO;
    const auto start_error = devices.start_all();
    zassert_equal(start_error.status, -EIO);
    zassert_str_equal(start_error.name, "z_probe");
    zassert_equal(motor->state(), DeviceState::stopped);
    zassert_equal(ref->state(), DeviceState::stopped);
    zassert_equal(stop_count, 2);
    zassert_mem_equal(stop_order, "ba", stop_count);
    last.start_status = 0;
    zassert_ok(devices.init_all(context).status);
    zassert_ok(devices.start_all().status);
    zassert_ok(devices.start_all().status);
    zassert_equal(first.start_count, 2);
    zassert_equal(motor->state(), DeviceState::started);
    zassert_equal(ref->state(), DeviceState::started);

    const CanFrame feedback{.id = feedback_id(CONFIG_ROBOT_M3508_ID), .size = 8,
                            .data = {0x10, 0, 0, 120, 0, 13, 40}};
    zassert_equal(can.try_submit(feedback).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(registered_m3508().latest(monotonic_us()).current_raw == 13,
                          100000, k_msleep(1)));

    const uint8_t result[]{0xa5, 1, 0, 0xff, 0x5d, 2, 0, 2, 0x43, 0x34};
    referee::ResultEvent event{};
    zassert_equal(uart_emul_put_rx_data(uart, result, sizeof(result)), sizeof(result));
    zassert_true(WAIT_FOR(referee::registered_referee().try_take_event(event),
                          100000, k_msleep(1)));
    zassert_equal(event.result.winner, 2);

    stop_count = 0;
    second.stop_status = -EBUSY;
    const auto stop_error = devices.stop_all();
    zassert_equal(stop_error.status, -EBUSY);
    zassert_str_equal(stop_error.name, "b_probe");
    zassert_equal(stop_count, 3);
    zassert_mem_equal(stop_order, "zba", stop_count);
    zassert_equal(devices.start_all().status, -EBUSY);
    second.stop_status = 0;
    zassert_ok(devices.stop_all().status);
    zassert_ok(devices.stop_all().status);
    zassert_equal(stop_count, 4);
    zassert_equal(stop_order[3], 'b');
    zassert_equal(registered_m3508().latest(monotonic_us()).state, Availability::link_down);
    zassert_equal(referee::registered_referee().latest(monotonic_us()).state, Availability::link_down);
    zassert_equal(can.state(), EndpointState::running);
    zassert_equal(serial.state(), EndpointState::running);

    zassert_ok(devices.start_all().status);
    last.state_ = DeviceState::error;
    last.init_status = -EIO;
    const auto retry_error = devices.init_all(context);
    zassert_equal(retry_error.status, -EIO);
    zassert_str_equal(retry_error.name, "z_probe");
    zassert_equal(stop_count, 6);
    zassert_mem_equal(stop_order + 4, "ba", 2);
    zassert_equal(motor->state(), DeviceState::stopped);
    zassert_equal(ref->state(), DeviceState::stopped);
}
#endif

ZTEST(transport, test_dji_device_over_can_endpoint)
{
    using namespace robot::device;
    using namespace robot::device::motor::dji;

    M3508 motor{{1}};
    motor.set_link(true);
    const CanFrame feedback{.id = 0x201, .size = 8, .data = {0x10, 0, 0, 120, 0, 4, 40}};
    zassert_equal(can.try_submit(feedback).result, SubmitResult::accepted);
    TxCompletion completion{};
    zassert_true(WAIT_FOR(can.try_take_completion(completion), 100000, k_msleep(1)));
    CanFrame received{};
    zassert_true(WAIT_FOR(can.read_latest(motor_feedback, received), 100000, k_msleep(1)));
    motor.receive(received);
    zassert_equal(motor.latest(monotonic_us()).state, Availability::online);

    C620CurrentGroup group{can, C620Group::ids_1_to_4};
    const auto now = monotonic_us();
    zassert_true(group.set_current_units(1, 400, now + 100000));
    zassert_true(group.set_current_units(2, -10, now + 100000));
    zassert_true(group.set_current_units(3, 300, now + 1));
    zassert_false(group.set_current_units(5, 100, now + 100000));
    const auto request = group.submit(now + 1);
    zassert_equal(request.result, SubmitResult::accepted);
    zassert_equal(group.submit(now).result, SubmitResult::busy);
    zassert_true(WAIT_FOR(can.try_take_completion(completion), 100000, k_msleep(1)));
    zassert_false(group.accept_completion({}));
    zassert_true(group.accept_completion(completion));
    zassert_true(group.latest_completion(completion));
    zassert_true(completion.ticket == request.ticket);
    zassert_equal(completion.outcome, TxOutcome::sent);
    zassert_true(WAIT_FOR(can.read_latest(motor_command, received), 100000, k_msleep(1)));
    const uint8_t bytes[]{0x01, 0x90, 0xff, 0xf6, 0, 0, 0, 0};
    zassert_mem_equal(received.data, bytes, sizeof(bytes));
}

ZTEST(transport, test_referee_device_over_uart_endpoint)
{
    using namespace robot::device;
    referee::Referee reader;
    reader.set_link(true);
#ifdef CONFIG_ROBOT_UART_INTERRUPT
    auto &endpoint = serial;
    const auto *port = uart;
#else
    auto &endpoint = async_serial;
    const auto *port = uart_async;
#endif
    const uint8_t result[]{0xa5, 1, 0, 0xff, 0x5d, 2, 0, 2, 0x43, 0x34};
    size_t received = 0;
    zassert_equal(uart_emul_put_rx_data(port, result, sizeof(result)), sizeof(result));
    while (received < sizeof(result)) {
        UartChunk chunk{};
        zassert_true(WAIT_FOR(endpoint.try_receive(chunk), 100000, k_msleep(1)));
        received += chunk.size;
        reader.receive(chunk);
    }
    zassert_equal(reader.latest(monotonic_us()).state, Availability::online);
    referee::ResultEvent event{};
    zassert_true(reader.try_take_event(event));
    zassert_equal(event.result.winner, 2);
}

#ifdef CONFIG_ROBOT_UART_DMA
ZTEST(transport, test_async_uart_requires_dma_resources)
{
    zassert_ok(serial2.stop());
    // The emulator exposes Async API, but this adapter has no DMA resources.
    zassert_equal(serial2.start(UartConfig{UartBackend::async_dma}), -ENOTSUP);
    zassert_equal(serial2.state(), EndpointState::faulted);
    zassert_ok(serial2.stop());
}

ZTEST(transport, test_async_uart_receives_offsets_across_buffers_and_restarts)
{
    uint8_t data[151];
    for (size_t i = 0; i < sizeof(data); ++i) {
        data[i] = static_cast<uint8_t>(i);
    }
    constexpr size_t first = 11;
    zassert_equal(uart_emul_put_rx_data(uart_async, data, first), first);
    UartChunk chunk{};
    zassert_true(WAIT_FOR(async_serial.try_receive(chunk), 100000, k_msleep(1)));
    zassert_equal(chunk.size, first);
    zassert_mem_equal(chunk.data, data, first);
    const auto session = chunk.session;
    const auto generation = chunk.generation;

    zassert_equal(uart_emul_put_rx_data(uart_async, data + first, sizeof(data) - first),
                  sizeof(data) - first);
    size_t received = first;
    while (received < sizeof(data)) {
        zassert_true(WAIT_FOR(async_serial.try_receive(chunk), 100000, k_msleep(1)));
        zassert_true(chunk.size != 0 && chunk.size <= sizeof(data) - received);
        zassert_equal(chunk.generation, generation);
        zassert_mem_equal(chunk.data, data + received, chunk.size);
        received += chunk.size;
    }
    zassert_false(async_serial.try_receive(chunk));

    zassert_ok(async_serial.stop());
    zassert_ok(async_serial.start(UartConfig{UartBackend::async_dma}));
    zassert_equal(uart_emul_put_rx_data(uart_async, data, 1), 1);
    zassert_true(WAIT_FOR(async_serial.try_receive(chunk), 100000, k_msleep(1)));
    zassert_not_equal(chunk.session, session);
    zassert_not_equal(chunk.generation, generation);
    zassert_equal(chunk.sequence, 1);
}

ZTEST(transport, test_async_uart_sends_copied_data_and_reports_abort)
{
    uint8_t payload[]{1, 5, 2, 6};
    const uint8_t expected[]{1, 5, 2, 6};
    auto request = async_serial.try_submit(payload, sizeof(payload));
    zassert_equal(request.result, SubmitResult::accepted);
    memset(payload, 0, sizeof(payload));
    TxCompletion completion{};
    zassert_true(WAIT_FOR(async_serial.try_take_completion(completion), 100000, k_msleep(1)));
    zassert_true(completion.ticket == request.ticket);
    zassert_equal(completion.outcome, TxOutcome::sent);
    zassert_equal(uart_emul_get_tx_data(uart_async, payload, sizeof(payload)), sizeof(payload));
    zassert_mem_equal(payload, expected, sizeof(payload));

    unsigned aborts = 0;
    uart_emul_callback_tx_data_ready_set(uart_async, [](const device *dev, size_t, void *ctx) {
        auto &count = *static_cast<unsigned *>(ctx);
        if (count++ == 0) {
            zassert_ok(uart_tx_abort(dev));
        }
    }, &aborts);
    const uint8_t large[64]{};
    request = async_serial.try_submit(large, sizeof(large));
    zassert_equal(request.result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(async_serial.try_take_completion(completion), 100000, k_msleep(1)));
    zassert_true(completion.ticket == request.ticket);
    zassert_equal(completion.outcome, TxOutcome::failed);
    zassert_false(async_serial.try_take_completion(completion));
    uart_emul_callback_tx_data_ready_set(uart_async, nullptr, nullptr);
    zassert_equal(uart_emul_flush_tx_data(uart_async), 32);

    request = async_serial.try_submit(expected, sizeof(expected));
    zassert_equal(request.result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(async_serial.try_take_completion(completion), 100000, k_msleep(1)));
    zassert_true(completion.ticket == request.ticket);
    zassert_equal(completion.outcome, TxOutcome::sent);
    uart_emul_flush_tx_data(uart_async);
}

#endif // CONFIG_ROBOT_UART_DMA

ZTEST(transport, test_can_callbacks_fan_out_and_preserve_cached_frames)
{
    CanFrame sent{.id = 0x128, .size = 8, .data = {0, 1, 2, 3, 4, 5, 6, 7}};
    send_can2(sent);
    zassert_ok(k_sem_take(&callback_exact_ready, K_MSEC(100)));
    zassert_ok(k_sem_take(&callback_masked_ready, K_MSEC(100)));
    zassert_not_equal(callback_exact.thread, k_current_get());
    zassert_equal(callback_exact.thread, callback_masked.thread);

    CanFrame received{};
    zassert_true(can2.try_receive(received, can2_fifo));
    const CallbackProbe *probes[]{&callback_exact, &callback_masked};
    for (const auto *probe : probes) {
        zassert_false(probe->in_isr);
        zassert_equal(probe->frame.id, sent.id);
        zassert_equal(probe->frame.size, sent.size);
        zassert_false(probe->frame.extended);
        zassert_mem_equal(probe->frame.data, sent.data, sent.size);
        zassert_equal(probe->frame.received_at_us, received.received_at_us);
        zassert_equal(probe->frame.session, received.session);
        zassert_equal(probe->frame.sequence, received.sequence);
    }
    zassert_true(can2.read_latest(callback_latest, received));
    zassert_equal(received.sequence, callback_exact.frame.sequence);
    zassert_equal(k_sem_count_get(&callback_extended_ready), 0);

    sent.id = 0x129;
    send_can2(sent);
    zassert_ok(k_sem_take(&callback_masked_ready, K_MSEC(100)));
    zassert_equal(callback_masked.frame.id, sent.id);
    zassert_equal(k_sem_count_get(&callback_exact_ready), 0);
    zassert_true(can2.try_receive(received, can2_fifo));

    sent.id = 0x128;
    sent.extended = true;
    send_can2(sent);
    zassert_ok(k_sem_take(&callback_extended_ready, K_MSEC(100)));
    zassert_equal(callback_extended.frame.id, sent.id);
    zassert_true(callback_extended.frame.extended);
    zassert_equal(k_sem_count_get(&callback_exact_ready), 0);
    zassert_equal(k_sem_count_get(&callback_masked_ready), 0);
    zassert_false(can2.try_receive(received, can2_fifo));
}

ZTEST(transport, test_can_callbacks_overflow_and_retire_on_stop)
{
    const CanFrame sent{.id = 0x12c, .size = 1, .data = {0x73}};
    atomic_t direct_calls{};
    zassert_equal(can.bind_rx(direct_callback, count_direct, &direct_calls), -EINVAL);
    zassert_ok(can2.bind_rx(direct_callback, count_direct, &direct_calls));
    zassert_equal(can2.bind_rx(direct_callback, count_direct, &direct_calls), -EBUSY);
    const auto before = can2.snapshot_stats();
    send_can2(sent);
    zassert_ok(k_sem_take(&callback_paused, K_MSEC(100)));
    zassert_equal(blocking_callback.stop_status, -EDEADLK);
    CanFrame received{};
    zassert_true(can2.try_receive(received, can2_fifo));

    for (int i = 0; i <= CONFIG_ROBOT_CAN_CALLBACK_QUEUE_DEPTH; ++i) {
        send_can2(sent);
        zassert_true(can2.try_receive(received, can2_fifo));
        zassert_equal(received.data[0], sent.data[0]);
    }
    zassert_equal(can2.snapshot_stats().rx_callback_dropped, before.rx_callback_dropped + 1);
    zassert_equal(can2.snapshot_stats().rx_dropped, before.rx_dropped);
    // Direct delivery did not wait for the blocked notifier, even when its
    // queue was full. Each driver callback already completed before TX done.
    zassert_equal(atomic_get(&direct_calls), CONFIG_ROBOT_CAN_CALLBACK_QUEUE_DEPTH + 2);
    zassert_equal(can2.stop(), -ETIMEDOUT);
    k_sem_give(&callback_release);
    zassert_ok(can2.stop());
    zassert_ok(can2.start({.loopback = true}));
    zassert_false(can2.try_receive(received, can2_fifo));
    // Drain invalidated notifications before submitting a new callback frame.
    k_msleep(10);
    zassert_equal(atomic_get(&blocking_callback.calls), 1);
    send_can2(sent);
    zassert_true(WAIT_FOR(atomic_get(&blocking_callback.calls) == 2, 100000, k_msleep(1)));
    zassert_true(can2.try_receive(received, can2_fifo));
    zassert_equal(atomic_get(&direct_calls), CONFIG_ROBOT_CAN_CALLBACK_QUEUE_DEPTH + 2);
    zassert_ok(can2.bind_rx(direct_callback, count_direct, &direct_calls));
    can2.unbind_rx(direct_callback, &direct_calls);
    send_can2(sent);
    zassert_true(WAIT_FOR(atomic_get(&blocking_callback.calls) == 3, 100000, k_msleep(1)));
    zassert_true(can2.try_receive(received, can2_fifo));
    zassert_equal(atomic_get(&direct_calls), CONFIG_ROBOT_CAN_CALLBACK_QUEUE_DEPTH + 2);
}

ZTEST(transport, test_can_frame_boundaries_and_filter)
{
    const auto completed_before = can.snapshot_stats().tx.sent;
    CanFrame tx{.id = 0x123, .received_at_us = 0, .size = 3, .extended = false,
                .data = {0x12, 0x34, 0x56}};
    zassert_true(can.try_submit(tx).result == SubmitResult::accepted);
    k_sleep(K_MSEC(10));
    CanFrame rx{};
    zassert_true(can.try_receive(rx, can1_rx));
    zassert_equal(rx.id, tx.id);
    zassert_equal(rx.size, tx.size);
    zassert_mem_equal(rx.data, tx.data, tx.size);

    tx.id = 0x124;
    zassert_true(can.try_submit(tx).result == SubmitResult::accepted);
    k_sleep(K_MSEC(10));
    zassert_false(can.try_receive(rx, can1_rx));
    zassert_equal(can.snapshot_stats().tx.sent - completed_before, 2);
    tx.size = 9;
    zassert_true(can.try_submit(tx).result == SubmitResult::invalid);
}

ZTEST(transport, test_can_overflow_preserves_queued_frame_order)
{
    const auto dropped_before = can.snapshot_stats().rx_dropped;
    constexpr int depth = CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH;
    CanFrame tx{.id = 0x123, .received_at_us = 0, .size = 1, .extended = false, .data = {}};

    for (int index = 0; index <= depth; ++index) {
        tx.data[0] = static_cast<uint8_t>(index);
        zassert_true(can.try_submit(tx).result == SubmitResult::accepted);
        TxCompletion completion{};
        zassert_true(WAIT_FOR(can.try_take_completion(completion), 100000, k_msleep(1)));
        zassert_equal(completion.outcome, TxOutcome::sent);
    }

    CanFrame rx{};
    for (int index = 0; index < depth; ++index) {
        zassert_true(can.try_receive(rx, can1_rx));
        zassert_equal(rx.data[0], static_cast<uint8_t>(index));
    }
    zassert_false(can.try_receive(rx, can1_rx));
    zassert_equal(can.snapshot_stats().rx_dropped - dropped_before, 1);

    zassert_true(can.try_submit(tx).result == SubmitResult::accepted);
    k_sleep(K_MSEC(10));
    zassert_true(can.try_receive(rx, can1_rx));
    zassert_equal(rx.data[0], tx.data[0]);
    zassert_false(can.try_receive(rx, can1_rx));
}

#ifdef CONFIG_ROBOT_UART_INTERRUPT
ZTEST(transport, test_uart_send_copies_and_fills_multiple_fifo_chunks)
{
    uint8_t tx[113];
    uint8_t expected[sizeof(tx)];
    for (size_t offset = 0; offset < sizeof(tx); ++offset) {
        tx[offset] = static_cast<uint8_t>(offset);
    }
    memcpy(expected, tx, sizeof(tx));
    zassert_true(serial.try_submit(tx, sizeof(tx)).result == SubmitResult::accepted);
    memset(tx, 0, sizeof(tx));
    k_sleep(K_MSEC(10));
    zassert_equal(uart_emul_get_tx_data(uart, tx, sizeof(tx)), sizeof(tx));
    zassert_mem_equal(tx, expected, sizeof(tx));
    zassert_equal(serial.snapshot_stats().tx.fifo_submitted, 1);
    zassert_equal(serial.snapshot_stats().tx.failed, 0);
}

ZTEST(transport, test_uart_overflow_marks_next_admitted_chunk)
{
    UartChunk chunk{};
    constexpr auto queue_bytes = CONFIG_ROBOT_UART_RX_QUEUE_DEPTH * sizeof(chunk.data);
    uint8_t burst[queue_bytes + sizeof(chunk.data)]{};
    const auto dropped_before = serial.snapshot_stats().rx_dropped_bytes;
    zassert_equal(uart_emul_put_rx_data(uart, burst, sizeof(burst)), sizeof(burst));
    k_sleep(K_MSEC(10));

    zassert_true(serial.try_receive(chunk));
    const auto initial_generation = chunk.generation;
    size_t bytes = chunk.size;
    while (serial.try_receive(chunk)) {
        zassert_equal(chunk.generation, initial_generation);
        bytes += chunk.size;
    }
    zassert_equal(bytes, queue_bytes);
    zassert_equal(serial.snapshot_stats().rx_dropped_bytes - dropped_before, sizeof(burst) - bytes);

    const uint8_t marker = 0x5a;
    zassert_equal(uart_emul_put_rx_data(uart, &marker, 1), 1);
    k_sleep(K_MSEC(10));
    zassert_true(serial.try_receive(chunk));
    zassert_not_equal(chunk.generation, initial_generation);
    zassert_equal(chunk.size, 1);
    zassert_equal(chunk.data[0], marker);
}

#endif // CONFIG_ROBOT_UART_INTERRUPT

ZTEST(transport, test_can_instances_and_latest_route)
{
    const auto first_stats = can.snapshot_stats();
    const auto second_stats = can2.snapshot_stats();
    auto frame = CanFrame{.id = 0x123, .size = 1, .data = {0x52}};
    const auto first = can2.try_submit(frame);
    frame.data[0] = 0x53;
    const auto second = can2.try_submit(frame);
    zassert_equal(first.result, SubmitResult::accepted);
    zassert_equal(second.result, SubmitResult::accepted);

    TxCompletion completion{};
    const TxTicket tickets[]{first.ticket, second.ticket};
    for (const auto ticket : tickets) {
        zassert_true(WAIT_FOR(can2.try_take_completion(completion), 100000, k_msleep(1)));
        zassert_true(completion.ticket == ticket);
        zassert_equal(completion.outcome, TxOutcome::sent);
    }
    zassert_false(can.try_receive(frame, can1_rx));
    zassert_false(can.try_receive(frame, can2_fifo));
    zassert_equal(can.snapshot_stats().tx.sent, first_stats.tx.sent);

    zassert_true(can2.try_receive(frame, can2_fifo));
    zassert_equal(frame.data[0], 0x52);
    const auto sequence = frame.sequence;
    zassert_true(can2.try_receive(frame, can2_fifo));
    zassert_equal(frame.data[0], 0x53);
    zassert_true(frame.sequence > sequence);
    zassert_false(can2.try_receive(frame, can2_fifo));
    const auto latest_sequence = frame.sequence;
    zassert_true(can2.read_latest(can2_latest, frame));
    zassert_equal(frame.data[0], 0x53);
    zassert_equal(frame.sequence, latest_sequence);
    zassert_true(can2.read_latest(can2_latest, frame));
    zassert_equal(can2.snapshot_stats().latest_overwritten, second_stats.latest_overwritten + 1);
    CanRouteStats route_stats{};
    zassert_true(can2.snapshot_route_stats(can2_fifo, route_stats));
    zassert_equal(route_stats.high_water, 2);
    zassert_false(can.snapshot_route_stats(can2_fifo, route_stats));
}

ZTEST(transport, test_can_section_mask_format_and_restart)
{
    zassert_ok(can2.stop());
    zassert_ok(can2.start({.loopback = true}));

    CanFrame frame{.id = 0x123, .size = 1, .data = {0x35}};
    CanFrame received{};
    zassert_equal(can.try_submit(frame).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(can.try_receive(received, can1_rx), 100000, k_msleep(1)));
    zassert_false(read_extended_can1(can, received));

    frame.extended = true;
    zassert_equal(can.try_submit(frame).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(read_extended_can1(can, received), 100000, k_msleep(1)));
    zassert_true(received.extended);
    zassert_equal(received.id, frame.id);
    zassert_false(can.try_receive(received, can1_rx));
    zassert_false(read_extended_can1(can2, received));

    frame.extended = false;
    frame.id = 0x12a;
    zassert_equal(can2.try_submit(frame).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(can2.try_receive(received, can2_fifo), 100000, k_msleep(1)));
    zassert_equal(received.id, frame.id);
    zassert_false(can2.read_latest(can2_latest, received));

    frame.id = 0x130;
    zassert_equal(can2.try_submit(frame).result, SubmitResult::accepted);
    TxCompletion completion{};
    for (int i = 0; i < 2; ++i) {
        zassert_true(WAIT_FOR(can2.try_take_completion(completion), 100000, k_msleep(1)));
        zassert_equal(completion.outcome, TxOutcome::sent);
    }
    zassert_false(can2.try_receive(received, can2_fifo));

    frame.id = 0x123;
    zassert_equal(can2.try_submit(frame).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(can2.read_latest(can2_latest, received), 100000, k_msleep(1)));
    const auto old_session = received.session;
    zassert_ok(can2.stop());
    zassert_ok(can2.start({.loopback = true}));
    zassert_false(can2.try_receive(received, can2_fifo));
    zassert_false(can2.read_latest(can2_latest, received));
    zassert_equal(can2.try_submit(frame).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(can2.try_receive(received, can2_fifo), 100000, k_msleep(1)));
    zassert_equal(received.sequence, 1);
    zassert_not_equal(received.session, old_session);
    zassert_ok(can2.stop());
    zassert_ok(can2.start({.loopback = true}));
}

ZTEST(transport, test_can_section_recovery_clears_routes)
{
    zassert_ok(can2.stop());
    zassert_ok(can2.start({.loopback = true}));
    const CanFrame frame{.id = 0x123, .size = 1, .data = {0x56}};
    CanFrame received{};
    zassert_equal(can2.try_submit(frame).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(can2.read_latest(can2_latest, received), 100000, k_msleep(1)));
    const auto old_session = received.session;

    // Take down the loopback controller while its endpoint is running.
    zassert_ok(can_stop(can2_device));
    zassert_equal(can2.try_submit(frame).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(can2.state() == EndpointState::recovering, 100000, k_msleep(1)));
    zassert_false(can2.try_receive(received, can2_fifo));
    zassert_false(can2.read_latest(can2_latest, received));

    zassert_ok(can_start(can2_device));
    zassert_ok(can2.recover());
    zassert_false(can2.try_receive(received, can2_fifo));
    zassert_false(can2.read_latest(can2_latest, received));
    zassert_equal(can2.try_submit(frame).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(can2.try_receive(received, can2_fifo), 100000, k_msleep(1)));
    zassert_equal(received.sequence, 1);
    zassert_not_equal(received.session, old_session);
    zassert_true(can2.read_latest(can2_latest, received));
    zassert_equal(received.sequence, 1);
    zassert_ok(can2.stop());
    zassert_ok(can2.start({.loopback = true}));
}

ZTEST(transport, test_duplicate_binding_and_startup_rollback)
{
    robot::drivers::ZephyrCan second_driver{can_device, CanBackend::cooperative_loopback};
    TxStorage<CanFrame, 1, 1> tx;
    CanEndpointStorage storage{second_driver, tx, CanBus::can1};
    CanEndpoint duplicate{storage};

    zassert_equal(can.start({.loopback = true}), -EALREADY);
    zassert_equal(duplicate.start({.loopback = true}), -EBUSY);
    zassert_equal(duplicate.state(), EndpointState::faulted);
    zassert_ok(duplicate.stop());
    zassert_ok(can.stop());
    // Leave room for the standard filter and make the extended filter fail.
    const can_filter native_filter{.id = 0x456, .mask = 0x7ff, .flags = 0};
    const auto ignore = [](const device *, can_frame *, void *) {};
    int existing[CONFIG_CAN_LOOPBACK_MAX_FILTERS - 1];
    for (auto &id : existing) {
        id = can_add_rx_filter(can_device, ignore, nullptr, &native_filter);
        zassert_true(id >= 0);
    }
    zassert_true(duplicate.start({.loopback = true}) < 0);
    zassert_equal(duplicate.state(), EndpointState::faulted);
    const int reused = can_add_rx_filter(can_device, ignore, nullptr, &native_filter);
    zassert_true(reused >= 0);
    can_remove_rx_filter(can_device, reused);
    for (int id : existing) {
        can_remove_rx_filter(can_device, id);
    }
    zassert_ok(duplicate.stop());
    zassert_ok(duplicate.start({.loopback = true}));
    zassert_ok(duplicate.stop());
    zassert_ok(can.start({.loopback = true}));
}

#ifdef CONFIG_ROBOT_UART_INTERRUPT
ZTEST(transport, test_uart_stop_settles_active_and_queued_requests)
{
    const auto before = serial2.snapshot_stats();
    uint8_t payload[64]{};
    const auto active = serial2.try_submit(payload, sizeof(payload));
    const auto queued = serial2.try_submit(payload, sizeof(payload));
    zassert_equal(active.result, SubmitResult::accepted);
    zassert_equal(queued.result, SubmitResult::accepted);

    const uint8_t rx_byte = 0x71;
    zassert_equal(uart_emul_put_rx_data(uart2, &rx_byte, 1), 1);
    UartChunk old{};
    zassert_true(WAIT_FOR(serial2.try_receive(old), 100000, k_msleep(1)));
    k_msleep(10);
    zassert_false(serial.try_receive(old));
    zassert_equal(serial2.snapshot_stats().tx.fifo_submitted, before.tx.fifo_submitted);
    const uint8_t pending = 0x72;
    zassert_equal(uart_emul_put_rx_data(uart2, &pending, 1), 1);
    zassert_ok(serial2.stop());
    zassert_equal(serial2.try_submit(payload, 1).result, SubmitResult::unavailable);
    zassert_ok(serial2.start(UartConfig{UartBackend::interrupt}));
    zassert_false(serial2.try_receive(old));

    TxCompletion completion{};
    zassert_true(serial2.try_take_completion(completion));
    zassert_true(completion.ticket == queued.ticket);
    zassert_equal(completion.outcome, TxOutcome::cancelled);
    zassert_true(serial2.try_take_completion(completion));
    zassert_true(completion.ticket == active.ticket);
    zassert_equal(completion.outcome, TxOutcome::unknown);
    zassert_false(serial2.try_take_completion(completion));

    zassert_equal(uart_emul_get_tx_data(uart2, payload, sizeof(payload)), 32);
    const auto reopened = serial2.try_submit(&rx_byte, 1);
    zassert_equal(reopened.result, SubmitResult::accepted);
    zassert_not_equal(reopened.ticket.session, active.ticket.session);
    zassert_true(WAIT_FOR(serial2.try_take_completion(completion), 100000, k_msleep(1)));
    zassert_true(completion.ticket == reopened.ticket);
    zassert_equal(completion.outcome, TxOutcome::fifo_submitted);
    zassert_equal(uart_emul_get_tx_data(uart2, payload, sizeof(payload)), 1);
    zassert_equal(payload[0], rx_byte);
}

ZTEST(transport, test_uart_line_fault_resets_only_its_endpoint)
{
    UartChunk chunk{};
    const uint8_t data = 0x6a;
    zassert_equal(uart_emul_put_rx_data(uart2, &data, 1), 1);
    zassert_true(WAIT_FOR(serial2.try_receive(chunk), 100000, k_msleep(1)));
    const auto old_session = chunk.session;
    const auto old_generation = chunk.generation;
    const auto before = serial2.snapshot_stats();
    const auto healthy_before = serial.snapshot_stats();

    for (uint32_t i = 1; i <= 3; ++i) {
        uart_emul_set_errors(uart2, UART_ERROR_FRAMING | UART_ERROR_OVERRUN);
        zassert_equal(uart_emul_put_rx_data(uart2, &data, 1), 1);
        zassert_true(WAIT_FOR(serial2.snapshot_stats().rx_errors == before.rx_errors + i,
                              100000, k_msleep(1)));
    }
    zassert_equal(serial2.state(), EndpointState::recovering);
    zassert_equal(serial2.try_submit(&data, 1).result, SubmitResult::unavailable);
    zassert_equal(uart_emul_put_rx_data(uart, &data, 1), 1);
    zassert_true(WAIT_FOR(serial.try_receive(chunk), 100000, k_msleep(1)));
    zassert_equal(chunk.data[0], data);
    zassert_equal(serial.snapshot_stats().rx_errors, healthy_before.rx_errors);
    zassert_equal(serial2.snapshot_stats().framing - before.framing, 3);
    zassert_equal(serial2.snapshot_stats().overrun - before.overrun, 3);
    zassert_ok(serial2.recover());
    zassert_equal(serial2.state(), EndpointState::running);
    zassert_equal(serial2.snapshot_stats().tx.recoveries - before.tx.recoveries, 1);
    zassert_false(serial2.try_receive(chunk));

    zassert_equal(uart_emul_put_rx_data(uart2, &data, 1), 1);
    zassert_true(WAIT_FOR(serial2.try_receive(chunk), 100000, k_msleep(1)));
    zassert_not_equal(chunk.session, old_session);
    zassert_not_equal(chunk.generation, old_generation);
    zassert_equal(chunk.sequence, 1);
}

#endif // CONFIG_ROBOT_UART_INTERRUPT

ZTEST(transport, test_priority_backpressure_and_fifo_order)
{
    TxStorage<uint8_t, 2, 4> queue;
    queue.open_session();
    const uint8_t normal = 0;
    const uint8_t high = 1;
    const TxOptions high_options{.priority = TxPriority::high};
    TxTicket tickets[6]{};
    for (size_t i = 0; i < 2; ++i) {
        const auto submitted = queue.submit(&normal, sizeof(normal), {});
        zassert_equal(submitted.result, SubmitResult::accepted);
        tickets[i] = submitted.ticket;
    }
    zassert_equal(queue.submit(&normal, sizeof(normal), {}).result, SubmitResult::busy);
    for (size_t i = 2; i < ARRAY_SIZE(tickets); ++i) {
        const auto submitted = queue.submit(&high, sizeof(high), high_options);
        zassert_equal(submitted.result, SubmitResult::accepted);
        tickets[i] = submitted.ticket;
    }
    zassert_equal(queue.submit(&high, sizeof(high), high_options).result, SubmitResult::busy);

    constexpr size_t order[]{2, 3, 4, 0, 5, 1};
    for (size_t i : order) {
        zassert_equal(queue.service(&tickets[i], [](void *arg, TxQueue::Slot &slot) {
            zassert_true(slot.completion.ticket == *static_cast<const TxTicket *>(arg));
            TxQueue::complete(slot, TxOutcome::sent, 0);
            return 0;
        }), ServiceWork::ready);
        // Early callbacks cannot release a slot until the application takes its result.
        zassert_equal(queue.submit(&normal, sizeof(normal), {}).result, SubmitResult::busy);
    }
    for (size_t i : order) {
        TxCompletion completion{};
        zassert_true(queue.take_completion(completion));
        zassert_true(completion.ticket == tickets[i]);
        zassert_equal(completion.outcome, TxOutcome::sent);
    }
    TxCompletion extra{};
    zassert_false(queue.take_completion(extra));
    zassert_equal(queue.stats().normal_high_water, 2);
    zassert_equal(queue.stats().high_high_water, 4);
}

ZTEST(transport, test_busy_hardware_and_deadline_on_both_heads)
{
    TxStorage<uint8_t, 2, 1> queue;
    queue.open_session();
    k_msleep(1);
    const uint8_t payload = 0;
    const auto expired = queue.submit(&payload, sizeof(payload), {.expires_at_us = monotonic_us()});
    zassert_equal(expired.result, SubmitResult::expired);

    const auto deadline = monotonic_us() + 100000;
    const auto normal = queue.submit(&payload, sizeof(payload), {.expires_at_us = deadline});
    const auto high = queue.submit(&payload, sizeof(payload),
                                   {.priority = TxPriority::high, .expires_at_us = deadline});
    zassert_equal(normal.result, SubmitResult::accepted);
    zassert_equal(high.result, SubmitResult::accepted);
    const auto busy = [](void *context, TxQueue::Slot &slot) {
        auto &attempts = *static_cast<unsigned *>(context);
        ++attempts;
        zassert_equal(slot.priority, TxPriority::high);
        return -EAGAIN;
    };
    unsigned attempts = 0;
    zassert_equal(queue.service(&attempts, busy), ServiceWork::retry);
    zassert_equal(queue.service(&attempts, busy), ServiceWork::retry);
    k_msleep(110);
    zassert_equal(queue.service(&attempts, busy), ServiceWork::idle);
    zassert_equal(attempts, 2);
    const TxTicket tickets[]{normal.ticket, high.ticket};
    for (const auto ticket : tickets) {
        TxCompletion completion{};
        zassert_true(queue.take_completion(completion));
        zassert_true(completion.ticket == ticket);
        zassert_equal(completion.outcome, TxOutcome::expired);
        zassert_equal(completion.submitted_at_us, 0);
    }
}

ZTEST(transport, test_concurrent_producers_share_one_fifo)
{
    for (size_t i = 0; i < ARRAY_SIZE(producers); ++i) {
        k_thread_create(&producers[i], producer_stacks[i],
                        K_THREAD_STACK_SIZEOF(producer_stacks[i]), submit_frames, nullptr, nullptr,
                        nullptr, K_PRIO_PREEMPT(0), 0, K_NO_WAIT);
    }
    uint64_t last_sequence = 0;
    unsigned received = 0;
    bool ordered = true;
    while (received < ARRAY_SIZE(producers) * requests_per_producer) {
        TxCompletion completion{};
        if (!WAIT_FOR(can.try_take_completion(completion), 100000, k_msleep(1))) {
            break;
        }
        ordered &= completion.outcome == TxOutcome::sent &&
                   completion.ticket.sequence > last_sequence;
        last_sequence = completion.ticket.sequence;
        ++received;
    }
    for (auto &producer : producers) {
        if (k_thread_join(&producer, K_MSEC(100)) != 0) {
            k_thread_abort(&producer);
        }
    }
    zassert_equal(received, ARRAY_SIZE(producers) * requests_per_producer);
    zassert_true(ordered);
    TxCompletion extra{};
    zassert_false(can.try_take_completion(extra));
}

ZTEST(transport, test_recovery_waits_for_in_flight_completion)
{
    TxStorage<uint8_t, 2, 1> queue;
    queue.open_session();
    const uint8_t payload = 0;
    const auto active = queue.submit(&payload, sizeof(payload), {});
    const auto queued = queue.submit(&payload, sizeof(payload), {});
    TxQueue::Slot *in_flight = nullptr;
    zassert_equal(queue.service(&in_flight, [](void *context, TxQueue::Slot &slot) {
        *static_cast<TxQueue::Slot **>(context) = &slot;
        return 0;
    }), ServiceWork::ready);
    queue.link_fault(-ENETUNREACH);
    queue.cancel_queued(-ENETUNREACH);
    zassert_equal(queue.submit(&payload, sizeof(payload), {}).result, SubmitResult::unavailable);
    const auto faults = queue.fault_count();
    zassert_false(queue.resume(faults));
    TxQueue::complete(*in_flight, TxOutcome::failed, -ENETUNREACH);
    zassert_true(queue.resume(faults));
    zassert_not_equal(queue.session(), active.ticket.session);
    TxCompletion completion{};
    zassert_true(queue.take_completion(completion));
    zassert_true(completion.ticket == queued.ticket);
    zassert_equal(completion.outcome, TxOutcome::cancelled);
    zassert_true(queue.take_completion(completion));
    zassert_true(completion.ticket == active.ticket);
    zassert_equal(completion.outcome, TxOutcome::failed);
    zassert_false(queue.take_completion(completion));
}

ZTEST_SUITE(transport, nullptr, start_transports, nullptr, drain_completions, nullptr);
