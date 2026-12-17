#pragma once

#include "communication/submit_result.hpp"

struct k_sem;

namespace robot::communication {

struct LinkSnapshot {
    EndpointState state;
    uint32_t session;
    uint32_t faults;
};

// Owned by the subscriber. Attach to one endpoint at a time and detach before
// disposing of the notification. Compare sessions after coalesced wakeups.
class LinkWatch {
public:
    explicit LinkWatch(k_sem &notification) : notification_(notification) {}
    LinkWatch(const LinkWatch &) = delete;
    LinkWatch &operator=(const LinkWatch &) = delete;

private:
    friend class TxQueue;
    k_sem &notification_;
    LinkWatch *next_{};
};

} // namespace robot::communication
