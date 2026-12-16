#include "communication/endpoint_setup.hpp"

namespace robot::communication {
namespace {

K_SEM_DEFINE(started, 0, 1);
K_SEM_DEFINE(work_ready, 0, 1);
atomic_t configured;
const ServiceEndpoint *endpoints;
size_t endpoint_count;

void run_service(void *, void *, void *)
{
    k_sem_take(&started, K_FOREVER);
    auto timeout = K_NO_WAIT;
    size_t first = 0;
    unsigned productive_rounds = 0;
    for (;;) {
        k_sem_take(&work_ready, timeout);
        bool ready = false;
        bool retry = false;
        for (size_t offset = 0; offset < endpoint_count; ++offset) {
            const auto work = endpoints[(first + offset) % endpoint_count].poll();
            ready |= work == ServiceWork::ready;
            retry |= work == ServiceWork::retry;
        }
        first = (first + 1) % endpoint_count;
        // Cap consecutive rounds so lower-priority workers can also run.
        if (ready && ++productive_rounds == 8) {
            k_sleep(K_TICKS(1));
            productive_rounds = 0;
        } else if (!ready) {
            productive_rounds = 0;
        }
        timeout = ready ? K_NO_WAIT : (retry ? K_MSEC(2) : K_FOREVER);
    }
}

K_THREAD_DEFINE(transport_service, CONFIG_ROBOT_TRANSPORT_STACK_SIZE, run_service, nullptr,
                nullptr, nullptr, K_PRIO_PREEMPT(1), 0, 0);

} // namespace

int start_service(const ServiceEndpoint *table, size_t count)
{
    if (table == nullptr || count == 0) {
        return -EINVAL;
    }
    if (!atomic_cas(&configured, 0, 1)) {
        return -EALREADY;
    }
    endpoints = table;
    endpoint_count = count;
    k_sem_give(&started);
    return 0;
}

void wake_service()
{
    k_sem_give(&work_ready);
}

#ifdef CONFIG_ROBOT_CAN
ServiceWork ServiceEndpoint::poll_can(void *endpoint)
{
    return static_cast<CanEndpoint *>(endpoint)->service();
}
#endif

#ifdef CONFIG_ROBOT_UART
ServiceWork ServiceEndpoint::poll_uart(void *endpoint)
{
    return static_cast<UartEndpoint *>(endpoint)->service();
}
#endif

} // namespace robot::communication
