#include "communication/endpoint_setup.hpp"

#include <zephyr/logging/log.h>

namespace robot::communication {
namespace {

LOG_MODULE_REGISTER(robot_communication);
K_SEM_DEFINE(work_ready, 0, 1);
K_SEM_DEFINE(shutdown_done, 0, 1);
K_MUTEX_DEFINE(service_control);
const ServiceEndpoint *endpoints;
size_t endpoint_count;
bool managed;
bool shutdown_requested;
int shutdown_status;

int configure(const ServiceEndpoint *table, size_t count, bool manage)
{
    if (table == nullptr || count == 0) {
        return -EINVAL;
    }
    ControlLock lock(service_control, K_FOREVER);
    if (endpoints) {
        return -EALREADY;
    }
    if (manage) {
        for (size_t index = 0; index < count; ++index) {
            table[index].queue().manage_completions(true);
        }
    }
    endpoints = table;
    endpoint_count = count;
    managed = manage;
    wake_service();
    return 0;
}

bool recover(const ServiceEndpoint &endpoint)
{
    if (endpoint.queue().state() != EndpointState::recovering) {
        return false;
    }
    const int status = endpoint.recover();
    if (status != 0 && status != -EAGAIN) {
        LOG_ERR("%s recovery failed: %d", endpoint.name(), status);
    }
    return status == -EAGAIN;
}

void shutdown_endpoints()
{
    shutdown_status = 0;
    for (size_t index = endpoint_count; index != 0; --index) {
        const auto &endpoint = endpoints[index - 1];
        const int status = endpoint.stop();
        if (status != 0) {
            LOG_ERR("%s stop failed: %d", endpoint.name(), status);
            if (shutdown_status == 0) {
                shutdown_status = status;
            }
        }
        while (TxCompletionDispatcher::drain(endpoint.queue(), endpoint.name(), 8)) {}
    }
    if (shutdown_status == 0) {
        for (size_t index = 0; index < endpoint_count; ++index) {
            endpoints[index].queue().manage_completions(false);
        }
        endpoints = nullptr;
        endpoint_count = 0;
        managed = false;
    }
    shutdown_requested = false;
    k_sem_give(&shutdown_done);
}

void run_service(void *, void *, void *)
{
    auto timeout = K_FOREVER;
    size_t first = 0;
    unsigned productive_rounds = 0;
    for (;;) {
        k_sem_take(&work_ready, timeout);
        bool ready = false;
        bool retry = false;
        {
            ControlLock lock(service_control, K_FOREVER);
            if (shutdown_requested) {
                shutdown_endpoints();
            }
            for (size_t offset = 0; offset < endpoint_count; ++offset) {
                const auto &endpoint = endpoints[(first + offset) % endpoint_count];
                const auto work = endpoint.poll();
                ready |= work == ServiceWork::ready;
                retry |= work == ServiceWork::retry;
                if (managed) {
                    retry |= recover(endpoint);
                    endpoint.queue().settle_faulted();
                    ready |= TxCompletionDispatcher::drain(endpoint.queue(), endpoint.name(), 8);
                }
            }
            first = endpoint_count ? (first + 1) % endpoint_count : 0;
        }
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
    return configure(table, count, false);
}

int start_communication_service(const ServiceEndpoint *table, size_t count)
{
    return configure(table, count, true);
}

int stop_communication_service()
{
    if (k_current_get() == transport_service) {
        return -EDEADLK;
    }
    {
        ControlLock lock(service_control, K_FOREVER);
        if (!managed) {
            return 0;
        }
        shutdown_requested = true;
    }
    wake_service();
    k_sem_take(&shutdown_done, K_FOREVER);
    return shutdown_status;
}

void wake_service()
{
    k_sem_give(&work_ready);
}

} // namespace robot::communication
