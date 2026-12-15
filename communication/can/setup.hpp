#pragma once

#include "communication/can/endpoint.hpp"
#include "communication/endpoint_storage.hpp"
#include "drivers/can/zephyr_can.hpp"

namespace robot::communication {

using drivers::CanFilter;

class CanRxRoute {
public:
    // Latest-value routes identify exactly one standard or extended CAN ID.
    explicit CanRxRoute(CanFilter filter) : filter_(filter), latest_only_(true) {}

    template<size_t Depth>
    CanRxRoute(CanFilter filter, CanFrame (&buffer)[Depth])
        : filter_(filter), latest_only_(false), fifo_(buffer) {}

private:
    friend class CanEndpoint;
    friend class CanEndpointStorage;

    CanFilter filter_;
    bool latest_only_;
    RxQueue<CanFrame> fifo_{};
    CanFrame latest_{};
    CanRouteStats stats_{};
    bool has_latest_{};
};

class CanEndpointStorage {
public:
    template<size_t Normal, size_t High, size_t Routes>
    CanEndpointStorage(drivers::ZephyrCan &driver, TxStorage<CanFrame, Normal, High> &tx,
                       CanRxRoute (&routes)[Routes])
        : driver_(driver), tx_(tx), routes_(routes), route_count_(Routes) {}
    CanEndpointStorage(const CanEndpointStorage &) = delete;

private:
    friend class CanEndpoint;

    static void receive(void *context, const CanFrame *frame);
    static void state_changed(void *context, CanState state, uint8_t tx, uint8_t rx);
    static int send(void *context, TxQueue::Slot &slot);
    void report_state(CanState state, uint8_t tx, uint8_t rx);
    CanState refresh_link();
    void clear_rx();
    int fault(int status);

    drivers::ZephyrCan &driver_;
    TxQueue &tx_;
    CanRxRoute *routes_;
    size_t route_count_;
    CanConfig config_{};
    k_spinlock rx_lock_{};
    CanStats stats_{};
    CanState link_{CanState::stopped};
    uint32_t link_version_{};
    uint32_t rx_sequence_{};
    uint8_t attempts_{};
    uint64_t next_attempt_us_{};
};

} // namespace robot::communication
