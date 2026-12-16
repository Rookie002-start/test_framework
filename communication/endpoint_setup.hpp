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
    constexpr ServiceEndpoint(CanEndpoint &endpoint) : endpoint_(&endpoint), poll_(poll_can) {}
#endif
#ifdef CONFIG_ROBOT_UART
    constexpr ServiceEndpoint(UartEndpoint &endpoint) : endpoint_(&endpoint), poll_(poll_uart) {}
#endif
    ServiceWork poll() const { return poll_(endpoint_); }

private:
#ifdef CONFIG_ROBOT_CAN
    static ServiceWork poll_can(void *endpoint);
#endif
#ifdef CONFIG_ROBOT_UART
    static ServiceWork poll_uart(void *endpoint);
#endif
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

#endif
