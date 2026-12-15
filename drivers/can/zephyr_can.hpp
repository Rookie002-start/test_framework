#pragma once

#include "common/can_frame.hpp"

struct can_frame;
struct device;

namespace robot::drivers {

struct CanFilter {
    uint32_t id;
    uint32_t mask;
    bool extended;
};

class ZephyrCan {
public:
    // The frame is valid during the callback. A null pointer marks a rejected frame.
    using Receive = void (*)(const CanFrame *);
    using TransmitDone = void (*)(int);

    constexpr explicit ZephyrCan(const device *controller) : controller_(controller) {}
    ZephyrCan(const ZephyrCan &) = delete;
    ZephyrCan &operator=(const ZephyrCan &) = delete;

    int start(CanFilter filter, bool loopback, Receive receive, TransmitDone tx_done);
    int try_send(const CanFrame &frame);
    CanState state() const;

private:
    static void on_receive(const device *, can_frame *raw, void *context);
    static void on_transmit_done(const device *, int status, void *context);

    const device *controller_;
    Receive receive_{};
    TransmitDone tx_done_{};
    bool started_{};
};

} // namespace robot::drivers
