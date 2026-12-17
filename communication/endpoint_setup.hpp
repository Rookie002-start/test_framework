#pragma once

#if defined(CONFIG_ROBOT_CAN) || defined(CONFIG_ROBOT_UART)

#ifdef CONFIG_ROBOT_CAN
#include "communication/can/setup.hpp"
#endif
#ifdef CONFIG_ROBOT_UART
#include "communication/uart/setup.hpp"
#endif

namespace robot::communication {

struct ServiceEndpoint {
#ifdef CONFIG_ROBOT_CAN
    constexpr ServiceEndpoint(CanEndpoint &endpoint)
        : endpoint_(&endpoint), ops_(ops<CanEndpoint>), name_("CAN") {}
#endif
#ifdef CONFIG_ROBOT_UART
    constexpr ServiceEndpoint(UartEndpoint &endpoint)
        : endpoint_(&endpoint), ops_(ops<UartEndpoint>), name_("UART") {}
#endif
    ServiceWork poll() const { return ops_.poll(endpoint_); }
    TxQueue &queue() const { return ops_.queue(endpoint_); }
    int recover() const { return ops_.recover(endpoint_); }
    int stop() const { return ops_.stop(endpoint_); }
    const char *name() const { return name_; }

private:
    struct Operations {
        ServiceWork (*poll)(void *);
        TxQueue &(*queue)(void *);
        int (*recover)(void *);
        int (*stop)(void *);
    };

    template<class Endpoint>
    static constexpr Operations ops{
        [](void *endpoint) { return static_cast<Endpoint *>(endpoint)->service(); },
        [](void *endpoint) -> TxQueue & { return static_cast<Endpoint *>(endpoint)->tx_queue(); },
        [](void *endpoint) { return static_cast<Endpoint *>(endpoint)->recover(); },
        [](void *endpoint) { return static_cast<Endpoint *>(endpoint)->stop(); },
    };

    void *endpoint_;
    const Operations &ops_;
    const char *name_;
};

// TX pump for low-level transport tests and callers managing their own endpoints.
int start_service(const ServiceEndpoint *endpoints, size_t count);

template<size_t Count>
int start_service(const ServiceEndpoint (&endpoints)[Count])
{
    return start_service(endpoints, Count);
}

// Transfer recovery and completion intake to the service. Use a static table
// of started endpoints. Managed TX callbacks run on the service thread and
// must return promptly. Serialize service lifecycle calls on one thread. After
// starting, stop devices before stopping the service.
int start_communication_service(const ServiceEndpoint *endpoints, size_t count);
int stop_communication_service();

template<size_t Count>
int start_communication_service(const ServiceEndpoint (&endpoints)[Count])
{
    return start_communication_service(endpoints, Count);
}

} // namespace robot::communication

#endif
