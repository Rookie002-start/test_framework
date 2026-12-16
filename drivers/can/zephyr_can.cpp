#include "drivers/can/zephyr_can.hpp"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>

namespace robot::drivers {
namespace {

CanState convert_state(enum can_state state)
{
    switch (state) {
    case CAN_STATE_ERROR_ACTIVE: return CanState::active;
    case CAN_STATE_ERROR_WARNING: return CanState::warning;
    case CAN_STATE_ERROR_PASSIVE: return CanState::passive;
    case CAN_STATE_BUS_OFF: return CanState::bus_off;
    case CAN_STATE_STOPPED: return CanState::stopped;
    }
    return CanState::unavailable;
}

} // namespace

void ZephyrCan::on_receive(const device *, can_frame *raw, void *context)
{
    auto &driver = *static_cast<ZephyrCan *>(context);
    if ((raw->flags & (CAN_FRAME_FDF | CAN_FRAME_RTR)) || raw->dlc > 8) {
        driver.receive_(driver.context_, nullptr);
        return;
    }
    CanFrame frame{};
    frame.id = raw->id;
    frame.received_at_us = k_ticks_to_us_floor64(k_uptime_ticks());
    frame.size = raw->dlc;
    frame.extended = (raw->flags & CAN_FRAME_IDE) != 0;
    memcpy(frame.data, raw->data, frame.size);
    driver.receive_(driver.context_, &frame);
}

bool ZephyrCan::can_retire_callbacks() const
{
    if (IS_ENABLED(CONFIG_SMP)) {
        return false;
    }
    if (backend_ == CanBackend::bxcan_irq) {
        // bxCAN stops the controller and resolves its mailboxes synchronously.
        return true;
    }
#ifdef CONFIG_CAN_LOOPBACK
    // The loopback worker never yields between taking a frame and completing
    // its callbacks. It must be cooperative and outrank the stop caller.
    return CONFIG_CAN_LOOPBACK_TX_THREAD_PRIORITY < 0 &&
           k_thread_priority_get(k_current_get()) > CONFIG_CAN_LOOPBACK_TX_THREAD_PRIORITY;
#else
    return false;
#endif
}

void ZephyrCan::remove_callbacks()
{
    for (size_t i = ARRAY_SIZE(filter_ids_); i > 0; --i) {
        auto &filter = filter_ids_[i - 1];
        if (filter >= 0) {
            can_remove_rx_filter(controller_, filter);
            filter = -1;
        }
    }
    can_set_state_change_callback(controller_, nullptr, nullptr);
}

int ZephyrCan::start(const CanFilter *filters, size_t filter_count, bool loopback, bool manual_recovery,
                     Receive receive, StateChanged state_changed, void *context)
{
    if (started_) {
        return -EALREADY;
    }
    if (controller_ == nullptr || !device_is_ready(controller_)) {
        return -ENODEV;
    }
    if (!can_retire_callbacks()) {
        return -ENOTSUP;
    }
    if (receive == nullptr || state_changed == nullptr ||
        (filter_count != 0 && filters == nullptr) || filter_count > ARRAY_SIZE(filter_ids_)) {
        return -EINVAL;
    }
    if (!claim_.acquire(controller_)) {
        return -EBUSY;
    }
    can_mode_t caps{};
    can_mode_t mode = loopback ? CAN_MODE_LOOPBACK : CAN_MODE_NORMAL;
    int status = can_get_capabilities(controller_, &caps);
#ifdef CONFIG_CAN_MANUAL_RECOVERY_MODE
    if (manual_recovery) {
        mode |= CAN_MODE_MANUAL_RECOVERY;
    }
#else
    if (manual_recovery) {
        status = -ENOTSUP;
    }
#endif
    if (status == 0) {
        status = (mode & ~caps) != 0 ? -ENOTSUP : can_set_mode(controller_, mode);
    }
    if (status != 0) {
        claim_.release();
        return status;
    }

    receive_ = receive;
    state_changed_ = state_changed;
    context_ = context;
    can_set_state_change_callback(controller_, [](const device *, enum can_state state,
                                                  can_bus_err_cnt count, void *arg) {
        auto &driver = *static_cast<ZephyrCan *>(arg);
        driver.state_changed_(driver.context_, convert_state(state), count.tx_err_cnt,
                              count.rx_err_cnt);
    }, this);
    for (size_t i = 0; i < filter_count; ++i) {
        const auto filter = filters[i];
        const can_filter native{filter.id, filter.mask,
                                static_cast<uint8_t>(filter.extended ? CAN_FILTER_IDE : 0)};
        status = can_add_rx_filter(controller_, on_receive, this, &native);
        if (status < 0) {
            remove_callbacks();
            claim_.release();
            return status;
        }
        filter_ids_[i] = status;
    }
    status = can_start(controller_);
    if (status != 0) {
        remove_callbacks();
        claim_.release();
        return status;
    }
    started_ = true;
    return 0;
}

int ZephyrCan::stop()
{
    if (!started_) {
        return 0;
    }
    if (!can_retire_callbacks()) {
        return -ENOTSUP;
    }
    remove_callbacks();
    const int status = can_stop(controller_);
    if (status == 0 || status == -EALREADY) {
        started_ = false;
        claim_.release();
        return 0;
    }
    return status;
}

int ZephyrCan::try_send(const CanFrame &frame, TransmitDone done, void *request)
{
    if (!valid_can_frame(frame) || done == nullptr) {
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
    return can_send(controller_, &raw, K_NO_WAIT, done, request);
}

CanState ZephyrCan::state(uint8_t &tx_errors, uint8_t &rx_errors) const
{
    enum can_state state;
    can_bus_err_cnt count{};
    if (!started_ || can_get_state(controller_, &state, &count) != 0) {
        return CanState::unavailable;
    }
    tx_errors = count.tx_err_cnt;
    rx_errors = count.rx_err_cnt;
    return convert_state(state);
}

int ZephyrCan::recover(uint32_t timeout_ms)
{
#ifdef CONFIG_CAN_MANUAL_RECOVERY_MODE
    return started_ ? can_recover(controller_, K_MSEC(timeout_ms)) : -ENODEV;
#else
    (void)timeout_ms;
    return -ENOTSUP;
#endif
}

} // namespace robot::drivers
