#include "communication/endpoint_setup.hpp"
#include "device/manager/device_manager.hpp"
#include "device/motor/dji/c620_current_group.hpp"
#include "device/motor/dji/m3508/m3508.hpp"
#include "device/motor/dji/m2006/m2006.hpp"
#include "device/motor/dji/protocol/c620.hpp"
#include "device/motor/dm/dm_device.hpp"
#include "device/referee/referee.hpp"
#include "runtime/device_runtime.hpp"

#include <zephyr/drivers/can.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/ztest.h>

using namespace robot::communication;
using namespace robot::device;
using namespace robot::device::motor::dji;

namespace {

constexpr auto *can_controller = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
constexpr auto *uart_controller = DEVICE_DT_GET(DT_ALIAS(robot_uart));
constinit robot::drivers::ZephyrCan can_driver{can_controller,
    robot::drivers::CanBackend::cooperative_loopback};
constinit robot::drivers::ZephyrUart uart_driver{uart_controller,
    robot::drivers::UartPlatform::cooperative_emulator};
TxStorage<CanFrame> can_tx;
TxStorage<UartPayload> uart_tx;
UartChunk uart_rx[CONFIG_ROBOT_UART_RX_QUEUE_DEPTH];
CanEndpointStorage can_storage{can_driver, can_tx, CanBus::can1};
UartEndpointStorage uart_storage{uart_driver, uart_tx, uart_rx};
CanEndpoint can{can_storage};
UartEndpoint uart{uart_storage};
CAN_RX_REGISTER(can1, group_command, CONFIG_ROBOT_M3508_ID <= 4 ? 0x200 : 0x1ff, 0x7ff, false);
#ifdef CONFIG_ROBOT_DM
CAN_RX_REGISTER(can1, dm_command, CONFIG_ROBOT_DM_ID, 0x7ff, false);
#endif

K_MSGQ_DEFINE(first_done, sizeof(TxCompletion), 4, alignof(TxCompletion));
K_MSGQ_DEFINE(second_done, sizeof(TxCompletion), 4, alignof(TxCompletion));
K_SEM_DEFINE(other_consumer, 0, 1);

void record(void *context, const TxCompletion &completion)
{
    zassert_ok(k_msgq_put(static_cast<k_msgq *>(context), &completion, K_NO_WAIT));
}

TxCompletionReceiver first{record, &first_done};
TxCompletionReceiver second{record, &second_done};
const uint8_t result_frame[]{0xa5, 1, 0, 0xff, 0x5d, 2, 0, 2, 0x43, 0x34};
const CanFrame feedback{.id = feedback_id(CONFIG_ROBOT_M3508_ID), .size = 8,
                        .data = {0x10, 0, 0, 120, 0, 13, 40}};

TxCompletion expect_completion(k_msgq &received, Submission submission, TxOutcome outcome)
{
    zassert_equal(submission.result, SubmitResult::accepted);
    TxCompletion completion{};
    zassert_ok(k_msgq_get(&received, &completion, K_MSEC(200)));
    zassert_true(completion.ticket == submission.ticket);
    zassert_equal(completion.outcome, outcome);
    return completion;
}

void send_result()
{
    zassert_equal(uart_emul_put_rx_data(uart_controller, result_frame, sizeof(result_frame)),
                  sizeof(result_frame));
}

} // namespace

ZTEST(managed_service, test_devices_completions_and_recovery)
{
    zassert_ok(can.start({.loopback = true, .recovery_interval_ms = 10, .recovery_attempts = 30}));
    UartConfig uart_config{UartBackend::interrupt};
    uart_config.consecutive_error_limit = 1;
    zassert_ok(uart.start(uart_config));
    static const ServiceEndpoint endpoints[]{can, uart};
    zassert_ok(start_communication_service(endpoints));

    DeviceManager devices;
    static const robot::runtime::DeviceRuntime runtime{K_PRIO_PREEMPT(3)};
    const DeviceContext context{&can, &uart, &runtime};
    zassert_ok(devices.init_all(context).status);
    zassert_ok(uart.claim_rx(other_consumer));
    const auto failed_start = devices.start_all();
    zassert_equal(failed_start.status, -EBUSY);
    zassert_str_equal(failed_start.name, "referee");
    zassert_equal(devices.find("m3508")->state(), DeviceState::stopped);
    uart.release_rx(other_consumer);
    zassert_ok(devices.init_all(context).status);
    zassert_ok(devices.start_all().status);
    zassert_equal(uart.claim_rx(other_consumer), -EBUSY);

    // The same CAN ID can have several outstanding requests with different handlers.
    first.attach();
    second.attach();
    k_sched_lock();
    const auto a = can.try_submit(feedback, {.receiver = &first});
    const auto b = can.try_submit(feedback, {.receiver = &second});
    k_sched_unlock();
    zassert_true(a.ticket != b.ticket);
    expect_completion(first_done, a, TxOutcome::sent);
    expect_completion(second_done, b, TxOutcome::sent);
    TxCompletion completion{};
    zassert_false(can.try_take_completion(completion));
    zassert_true(WAIT_FOR(registered_m3508().latest(monotonic_us()).state == Availability::online,
                          100000, k_msleep(1)));

#ifdef CONFIG_ROBOT_M2006
    const CanFrame c610_feedback{.id = feedback_id(CONFIG_ROBOT_M2006_ID), .size = 8,
                                 .data = {0x10, 0, 0, 120, 0, 27, 0, 0}};
    expect_completion(first_done, can.try_submit(c610_feedback, {.receiver = &first}), TxOutcome::sent);
    zassert_equal(registered_m2006().latest(monotonic_us()).current_raw, 27);
    zassert_true(registered_m2006().is_online(monotonic_us()));
    zassert_true(&registered_c620_group() == &registered_c610_group());
    zassert_false(registered_c610_group().set_current_units(CONFIG_ROBOT_M2006_ID, 10001,
                                                            monotonic_us() + 10000));
#endif
#ifdef CONFIG_ROBOT_DM
    const CanFrame dm_feedback{.id = CONFIG_ROBOT_DM_MASTER_ID, .size = 8,
        .data = {0x10 | (CONFIG_ROBOT_DM_ID & 0xf), 0xff, 0xff, 0, 0, 0, 40, 41}};
    expect_completion(first_done, can.try_submit(dm_feedback, {.receiver = &first}), TxOutcome::sent);
    zassert_true(robot::device::motor::dm::registered_dm().is_online(monotonic_us()));
    zassert_equal(robot::device::motor::dm::registered_dm().latest(monotonic_us()).rotor_temperature_c, 41);
    const auto mit = robot::device::motor::dm::submit_dm(
        robot::device::motor::dm::MitCommand{0, 0, 0, 0, 0}, monotonic_us() + 100000);
    zassert_equal(mit.result, SubmitResult::accepted);
    CanFrame mit_sent{};
    zassert_true(WAIT_FOR(can.read_latest(dm_command, mit_sent), 100000, k_msleep(1)));
    const uint8_t mit_zero[]{0x7f, 0xff, 0x7f, 0xf0, 0, 0, 0x07, 0xff};
    zassert_mem_equal(mit_sent.data, mit_zero, sizeof(mit_zero));
#endif

    const uint8_t byte = 0x42;
    expect_completion(first_done, uart.try_submit(&byte, 1, {.receiver = &first}),
                      TxOutcome::fifo_submitted);
    zassert_false(uart.try_take_completion(completion));
    send_result();
    UartChunk ignored{};
    zassert_false(uart.try_receive(ignored));
    referee::ResultEvent event{};
    zassert_true(WAIT_FOR(referee::registered_referee().try_take_event(event), 100000, k_msleep(1)));
    zassert_equal(event.result.winner, 2);

    const auto cancelled_before = can.snapshot_stats().tx.cancelled;
    k_sched_lock();
    const auto stale = can.try_submit(feedback, {.receiver = &first});
    first.detach();
    first.attach();
    const auto live = can.try_submit(feedback, {.receiver = &first});
    k_sched_unlock();
    zassert_equal(stale.result, SubmitResult::accepted);
    expect_completion(first_done, live, TxOutcome::sent);
    zassert_equal(can.snapshot_stats().tx.cancelled, cancelled_before + 1);
    zassert_equal(k_msgq_num_used_get(&first_done), 0);

    auto &group = registered_c620_group();
    auto now = monotonic_us();
    zassert_true(group.set_current_units(CONFIG_ROBOT_M3508_ID, 300, now + 500000));
#ifdef CONFIG_ROBOT_M2006
    zassert_true(group.set_current_units(CONFIG_ROBOT_M2006_ID, -10000, now + 500000));
#endif
    const auto command = group.submit(now);
    zassert_equal(command.result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(group.latest_completion(completion), 100000, k_msleep(1)));
    zassert_true(completion.ticket == command.ticket);
    CanFrame current_sent{};
    zassert_true(WAIT_FOR(can.read_latest(group_command, current_sent), 100000, k_msleep(1)));
    const unsigned m3508_slot = (CONFIG_ROBOT_M3508_ID - 1) % 4;
    zassert_equal(current_sent.data[2 * m3508_slot], 0x01);
    zassert_equal(current_sent.data[2 * m3508_slot + 1], 0x2c);
#ifdef CONFIG_ROBOT_M2006
    const unsigned m2006_slot = (CONFIG_ROBOT_M2006_ID - 1) % 4;
    zassert_equal(current_sent.data[2 * m2006_slot], 0xd8);
    zassert_equal(current_sent.data[2 * m2006_slot + 1], 0xf0);
#endif

    // Force a transport fault beneath the endpoint. The service owns recover().
    const auto old_can_session = can.link_snapshot().session;
    zassert_ok(can_stop(can_controller));
    zassert_equal(can.try_submit(feedback).result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(can.state() == EndpointState::recovering &&
                          registered_m3508().latest(monotonic_us()).state == Availability::timed_out,
                          100000, k_msleep(1)));
    zassert_ok(can_start(can_controller));
    zassert_true(WAIT_FOR(can.link_snapshot().session != old_can_session, 200000, k_msleep(1)));
    now = monotonic_us();
    const auto neutral = group.submit(now);
    zassert_equal(neutral.result, SubmitResult::accepted);
    zassert_true(WAIT_FOR(group.latest_completion(completion) && completion.ticket == neutral.ticket,
                          100000, k_msleep(1)));
    CanFrame sent{};
    zassert_true(WAIT_FOR(can.read_latest(group_command, sent), 100000, k_msleep(1)));
    const uint8_t zero[8]{};
    zassert_mem_equal(sent.data, zero, sizeof(zero));
    expect_completion(first_done, can.try_submit(feedback, {.receiver = &first}), TxOutcome::sent);
    zassert_true(registered_m3508().is_online(monotonic_us()));

    const auto old_uart_session = uart.link_snapshot().session;
    uart_emul_set_errors(uart_controller, UART_ERROR_FRAMING | UART_ERROR_OVERRUN);
    zassert_equal(uart_emul_put_rx_data(uart_controller, &byte, 1), 1);
    zassert_true(WAIT_FOR(uart.link_snapshot().session != old_uart_session &&
                          !referee::registered_referee().latest(monotonic_us()).game_valid &&
                          referee::registered_referee().latest(monotonic_us()).state ==
                              Availability::waiting_feedback, 200000, k_msleep(1)));
    send_result();
    zassert_true(WAIT_FOR(referee::registered_referee().try_take_event(event), 100000, k_msleep(1)));
    zassert_not_equal(event.session, old_uart_session);

    zassert_ok(devices.stop_all().status);
    expect_completion(first_done, can.try_submit(feedback, {.receiver = &first}), TxOutcome::sent);
#ifdef CONFIG_ROBOT_M2006
    expect_completion(first_done, can.try_submit(c610_feedback, {.receiver = &first}), TxOutcome::sent);
    zassert_equal(registered_m2006().latest(monotonic_us()).state, Availability::link_down);
#endif
#ifdef CONFIG_ROBOT_DM
    expect_completion(first_done, can.try_submit(dm_feedback, {.receiver = &first}), TxOutcome::sent);
    zassert_equal(robot::device::motor::dm::registered_dm().latest(monotonic_us()).state,
                  Availability::link_down);
#endif
    send_result();
    k_msleep(20);
    zassert_ok(devices.start_all().status);
    zassert_true(WAIT_FOR(registered_m3508().latest(monotonic_us()).state == Availability::waiting_feedback &&
                          referee::registered_referee().latest(monotonic_us()).state ==
                              Availability::waiting_feedback, 100000, k_msleep(1)));
    zassert_false(referee::registered_referee().try_take_event(event));
    zassert_ok(devices.stop_all().status);
    first.detach();
    second.detach();
    zassert_ok(stop_communication_service());
    zassert_equal(can.state(), EndpointState::stopped);
    zassert_equal(uart.state(), EndpointState::stopped);
}

ZTEST(managed_service, test_faulted_in_flight_request_settles_once)
{
    TxStorage<uint8_t, 1, 1> queue;
    queue.open_session();
    const uint8_t byte = 0;
    const auto request = queue.submit(&byte, 1, {});
    zassert_equal(request.result, SubmitResult::accepted);
    TxQueue::Slot *owned_by_driver = nullptr;
    zassert_equal(queue.service(&owned_by_driver, [](void *context, TxQueue::Slot &slot) {
        *static_cast<TxQueue::Slot **>(context) = &slot;
        return 0;
    }), ServiceWork::ready);
    queue.record_error(-ETIMEDOUT);
    queue.set_state(EndpointState::faulted);
    queue.settle_faulted();
    TxCompletion completion{};
    zassert_true(queue.take_completion(completion));
    zassert_true(completion.ticket == request.ticket);
    zassert_equal(completion.outcome, TxOutcome::unknown);
    zassert_equal(completion.backend_status, -ETIMEDOUT);
    TxQueue::complete(*owned_by_driver, TxOutcome::sent, 0);
    zassert_false(queue.take_completion(completion));
}

ZTEST_SUITE(managed_service, nullptr, nullptr, nullptr, nullptr, nullptr);
