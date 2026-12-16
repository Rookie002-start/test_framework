#pragma once

#include "communication/can/endpoint.hpp"
#include "communication/endpoint_storage.hpp"
#include "drivers/can/zephyr_can.hpp"

namespace robot::communication {

using drivers::CanFilter;

enum class CanBus { can1, can2 };

class CanRxRoute {
public:
    CanRxRoute() : latest_only_(true) {}

    template<size_t Depth>
    explicit CanRxRoute(CanFrame (&buffer)[Depth]) : latest_only_(false), fifo_(buffer) {}

private:
    friend class CanEndpoint;
    friend class CanEndpointStorage;

    const bool latest_only_;
    RxQueue<CanFrame> fifo_{};
    CanFrame latest_{};
    CanRouteStats stats_{};
    bool has_latest_{};
};

struct CanRxRegistration {
    CanFilter filter;
    CanRxRoute &route;
};

struct CanRxRegistry;

class CanEndpointStorage {
public:
    template<size_t Normal, size_t High>
    CanEndpointStorage(drivers::ZephyrCan &driver, TxStorage<CanFrame, Normal, High> &tx,
                       CanBus bus)
        : CanEndpointStorage(driver, static_cast<TxQueue &>(tx), bus) {}
    CanEndpointStorage(const CanEndpointStorage &) = delete;

private:
    friend class CanEndpoint;

    CanEndpointStorage(drivers::ZephyrCan &driver, TxQueue &tx, CanBus bus);
    static void receive(void *context, const CanFrame *frame);
    static void state_changed(void *context, CanState state, uint8_t tx, uint8_t rx);
    static int send(void *context, TxQueue::Slot &slot);
    void report_state(CanState state, uint8_t tx, uint8_t rx);
    CanState refresh_link();
    void clear_rx();
    int fault(int status);

    drivers::ZephyrCan &driver_;
    TxQueue &tx_;
    CanRxRegistry &registry_;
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

// Declare at namespace scope in a .cpp built into the app target, using can1
// or can2. Pass a static CanFrame array for FIFO, or omit it for Latest
// (full ID mask).
// The name is the handle used by the endpoint receive and stats APIs.
#define CAN_RX_REGISTER(bus, name, id, mask, extended, ...)                                      \
    static_assert(::robot::communication::CanBus::bus == ::robot::communication::CanBus::can1 || \
                  ::robot::communication::CanBus::bus == ::robot::communication::CanBus::can2);  \
    static_assert(((id) | (mask)) <= ::robot::can_id_limit(extended), "Invalid CAN ID or mask"); \
    static ::robot::communication::CanRxRoute name##_route{__VA_ARGS__};                         \
    static constinit const ::robot::communication::CanRxRegistration name                      \
        __attribute__((used, section("._robot_" #bus "_rx.static." #name),                        \
                       aligned(alignof(::robot::communication::CanRxRegistration)))) = {        \
            {(id), (mask), (extended)}, name##_route}
