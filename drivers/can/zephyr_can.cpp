#include "drivers/can/zephyr_can.hpp"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>

namespace robot::drivers {

void ZephyrCan::on_receive(const device *, can_frame *raw, void *context)
{
    auto &driver = *static_cast<ZephyrCan *>(context);
    if ((raw->flags & (CAN_FRAME_FDF | CAN_FRAME_RTR)) || raw->dlc > 8) {
        driver.receive_(nullptr);
        return;
    }

    CanFrame frame{};
    frame.id = raw->id;
    frame.received_at_us = k_ticks_to_us_floor64(k_uptime_ticks());
    frame.size = raw->dlc;
    frame.extended = (raw->flags & CAN_FRAME_IDE) != 0;
    memcpy(frame.data, raw->data, frame.size);
    driver.receive_(&frame);
}

void ZephyrCan::on_transmit_done(const device *, int status, void *context)
{
    static_cast<ZephyrCan *>(context)->tx_done_(status);
}

int ZephyrCan::start(CanFilter filter, bool loopback, Receive receive, TransmitDone tx_done)
{
    if (started_) {
        return -EALREADY;
    }
    if (controller_ == nullptr || !device_is_ready(controller_)) {
        return -ENODEV;
    }
    if ((filter.id | filter.mask) > can_id_limit(filter.extended) ||
        receive == nullptr || tx_done == nullptr) {
        return -EINVAL;
    }

    int status = can_set_mode(controller_, loopback ? CAN_MODE_LOOPBACK : CAN_MODE_NORMAL);
    if (status != 0) {
        return status;
    }

    receive_ = receive;
    tx_done_ = tx_done;
    const can_filter raw_filter{filter.id, filter.mask,
                                static_cast<uint8_t>(filter.extended ? CAN_FILTER_IDE : 0)};
    const int filter_id = can_add_rx_filter(controller_, on_receive, this, &raw_filter);
    if (filter_id < 0) {
        return filter_id;
    }
    status = can_start(controller_);
    if (status != 0) {
        can_remove_rx_filter(controller_, filter_id);
        return status;
    }
    started_ = true;
    return 0;
}

int ZephyrCan::try_send(const CanFrame &frame)
{
    if (!valid_can_frame(frame)) {
        return -EINVAL;
    }
    if (!started_) {
        return -ENODEV;
    }

    can_frame raw{};
    raw.id = frame.id;
    raw.dlc = frame.size;
    raw.flags = frame.extended ? CAN_FRAME_IDE : 0;
    memcpy(raw.data, frame.data, frame.size);
    return can_send(controller_, &raw, K_NO_WAIT, on_transmit_done, this);
}

CanState ZephyrCan::state() const
{
    enum can_state state;
    if (!started_ || can_get_state(controller_, &state, nullptr) != 0) {
        return CanState::unavailable;
    }

    switch (state) {
    case CAN_STATE_ERROR_ACTIVE: return CanState::active;
    case CAN_STATE_ERROR_WARNING: return CanState::warning;
    case CAN_STATE_ERROR_PASSIVE: return CanState::passive;
    case CAN_STATE_BUS_OFF: return CanState::bus_off;
    case CAN_STATE_STOPPED: return CanState::stopped;
    }
    return CanState::unavailable;
}

} // namespace robot::drivers
