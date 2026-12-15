#include "communication/can/endpoint.hpp"
#include "communication/can/setup.hpp"
#include "drivers/can/zephyr_can.hpp"

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

namespace robot::communication {
namespace {

K_MSGQ_DEFINE(can_rx, sizeof(CanFrame), CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH, alignof(CanFrame));
drivers::ZephyrCan *can_port;
atomic_t rx_dropped;
atomic_t tx_completed;
atomic_t tx_failed;

void receive_callback(const CanFrame *frame)
{
    if (frame == nullptr || k_msgq_put(&can_rx, frame, K_NO_WAIT) != 0) {
        atomic_inc(&rx_dropped);
    }
}

void send_callback(int status)
{
    atomic_inc(status == 0 ? &tx_completed : &tx_failed);
}

} // namespace

int start_can(drivers::ZephyrCan &controller, drivers::CanFilter filter, bool loopback)
{
    if (can_port != nullptr) {
        return -EALREADY;
    }
    const int status = controller.start(filter, loopback, receive_callback, send_callback);
    if (status == 0) {
        can_port = &controller;
    }
    return status;
}

SubmitResult try_send_can(const CanFrame &frame)
{
    if (!valid_can_frame(frame)) {
        return SubmitResult::invalid;
    }
    if (can_port == nullptr) {
        return SubmitResult::unavailable;
    }

    const int status = can_port->try_send(frame);
    if (status == 0) {
        return SubmitResult::accepted;
    }
    if (status == -EAGAIN) {
        return SubmitResult::busy;
    }
    atomic_inc(&tx_failed);
    return SubmitResult::unavailable;
}

bool try_receive_can(CanFrame &frame)
{
    return k_msgq_get(&can_rx, &frame, K_NO_WAIT) == 0;
}

CanState can_state()
{
    return can_port == nullptr ? CanState::unavailable : can_port->state();
}

CanStats can_stats()
{
    return {static_cast<uint32_t>(atomic_get(&rx_dropped)),
            static_cast<uint32_t>(atomic_get(&tx_completed)),
            static_cast<uint32_t>(atomic_get(&tx_failed))};
}

} // namespace robot::communication
