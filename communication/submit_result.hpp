#pragma once

#include <stdint.h>

namespace robot::communication {

enum class SubmitResult { accepted, busy, invalid, unavailable, expired };
enum class TxPriority { normal, high };
enum class TxOutcome { sent, fifo_submitted, expired, cancelled, failed, unknown };
enum class EndpointState { stopped, starting, running, recovering, quiescing, faulted };

class TxCompletionReceiver;

struct TxOptions {
    TxPriority priority = TxPriority::normal;
    uint64_t expires_at_us = 0; // Zero means no deadline.
    TxCompletionReceiver *receiver = nullptr; // Managed communication service only.
    uint32_t required_session = 0; // Zero accepts the current link session.
};

struct TxTicket {
    uint32_t session;
    uint64_t sequence;
    bool operator==(const TxTicket &) const = default;
};

struct Submission {
    SubmitResult result;
    TxTicket ticket{}; // Valid for accepted requests.
};

struct TxCompletion {
    TxTicket ticket;
    TxOutcome outcome;
    int backend_status;
    uint64_t completed_at_us;
    uint64_t queued_at_us;
    uint64_t submitted_at_us; // Zero if the backend never accepted the request.
};

struct TxStats {
    uint32_t normal_high_water;
    uint32_t high_high_water;
    uint32_t busy;
    uint32_t unavailable;
    uint32_t invalid;
    uint32_t expired;
    uint32_t cancelled;
    uint32_t sent;
    uint32_t fifo_submitted;
    uint32_t failed;
    uint32_t unknown;
    uint32_t recoveries;
    int last_error;
    uint64_t last_error_at_us;
};

// All transport timestamps use monotonic microseconds at kernel tick resolution.
uint64_t monotonic_us();

} // namespace robot::communication
