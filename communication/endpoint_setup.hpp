#pragma once

#include "communication/can/setup.hpp"
#include "communication/uart/setup.hpp"

namespace robot::communication {

struct ServiceEndpoint {
    constexpr ServiceEndpoint(CanEndpoint &endpoint) : endpoint_(&endpoint), poll_(poll_can) {}
    constexpr ServiceEndpoint(UartEndpoint &endpoint) : endpoint_(&endpoint), poll_(poll_uart) {}
    ServiceWork poll() const { return poll_(endpoint_); }

private:
    static ServiceWork poll_can(void *endpoint);
    static ServiceWork poll_uart(void *endpoint);
    void *endpoint_;
    ServiceWork (*poll_)(void *);
};

// Call once with a static endpoint table. The service performs one dispatch
// per endpoint each round. The application owns recovery and completion intake.
int start_service(const ServiceEndpoint *endpoints, size_t count);

template<size_t Count>
int start_service(const ServiceEndpoint (&endpoints)[Count])
{
    return start_service(endpoints, Count);
}

} // namespace robot::communication
