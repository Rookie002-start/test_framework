#pragma once

#include "common/can_frame.hpp"
#include "communication/submit_result.hpp"

#include <stddef.h>

namespace robot::communication {

using ::robot::CanFrame;
using ::robot::CanState;

struct CanStats {
    TxStats tx;
    uint32_t rx_dropped;
    uint32_t rx_invalid;
    uint32_t rx_callback_dropped;
    uint32_t latest_overwritten;
    uint32_t bus_off;
    uint32_t warnings;
    uint32_t passive;
    uint8_t tx_error_counter;
    uint8_t rx_error_counter;
};

struct CanRouteStats {
    uint32_t high_water;
    uint32_t dropped;
    uint32_t overwritten;
};

struct CanConfig {
    bool loopback = false;
    bool manual_recovery = false;
    uint16_t recovery_interval_ms = 20;
    uint8_t recovery_attempts = 10;
};

class CanEndpointStorage;
struct CanRxRegistration;
struct ServiceEndpoint;
enum class ServiceWork;

class CanEndpoint {
public:
    explicit constexpr CanEndpoint(CanEndpointStorage &storage) : storage_(storage) {}
    CanEndpoint(const CanEndpoint &) = delete;
    CanEndpoint &operator=(const CanEndpoint &) = delete;

    // Lifecycle methods belong to one control thread. recover() makes one
    // bounded attempt and returns -EAGAIN while its retry budget remains.
    // Stop successfully before destroying the endpoint's driver or storage.
    // Lifecycle calls from the CAN notification thread return -EDEADLK.
    int start(CanConfig config = {});
    int stop();
    int recover();
    EndpointState state() const;
    CanState link_state() const;

    Submission try_submit(const CanFrame &frame, TxOptions options = {});
    bool try_take_completion(TxCompletion &completion);
    bool try_receive(CanFrame &frame, const CanRxRegistration &registration);
    bool read_latest(const CanRxRegistration &registration, CanFrame &frame);
    CanStats snapshot_stats() const;
    bool snapshot_route_stats(const CanRxRegistration &registration, CanRouteStats &stats) const;

private:
    friend struct ServiceEndpoint;
    ServiceWork service();
    CanEndpointStorage &storage_;
};

} // namespace robot::communication
