#pragma once

#include "common/can_frame.hpp"
#include "drivers/device_claim.hpp"

#include <stddef.h>

struct can_frame;

namespace robot::drivers {

// Select the callback retirement contract implemented by the native backend.
enum class CanBackend { bxcan_irq, cooperative_loopback };

struct CanFilter {
    uint32_t id;
    uint32_t mask;
    bool extended;
};

class ZephyrCan {
public:
    using Receive = void (*)(void *, const CanFrame *);
    using StateChanged = void (*)(void *, CanState, uint8_t, uint8_t);

    constexpr ZephyrCan(const ::device *controller, CanBackend backend)
        : controller_(controller), backend_(backend) {}
    ZephyrCan(const ZephyrCan &) = delete;
    ZephyrCan &operator=(const ZephyrCan &) = delete;

    int start(const CanFilter *filters, size_t filter_count, bool loopback, bool manual_recovery,
              Receive receive, StateChanged state_changed, void *context);
    int stop();
    using TransmitDone = void (*)(const ::device *, int, void *);
    int try_send(const CanFrame &frame, TransmitDone done, void *request);
    CanState state(uint8_t &tx_errors, uint8_t &rx_errors) const;
    int recover(uint32_t timeout_ms);

private:
    static void on_receive(const ::device *, can_frame *raw, void *context);
    bool can_retire_callbacks() const;
    void remove_callbacks();

    const ::device *controller_;
    CanBackend backend_;
    DeviceClaim claim_{};
    Receive receive_{};
    StateChanged state_changed_{};
    void *context_{};
    int filter_ids_[2]{-1, -1};
    bool started_{};
};

} // namespace robot::drivers
