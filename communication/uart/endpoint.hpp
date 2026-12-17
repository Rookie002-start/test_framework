#pragma once

#include "communication/link.hpp"
#include "drivers/uart/uart_types.hpp"

#include <stddef.h>
#include <stdint.h>

namespace robot::communication {

using drivers::UartBackend;

struct UartChunk {
    uint64_t received_at_us;
    uint32_t session;
    uint32_t sequence;
    // Reset framing before consuming a chunk from a new generation.
    uint32_t generation;
    uint8_t size;
    uint8_t data[32];
};

struct UartStats {
    TxStats tx;
    uint32_t rx_dropped_bytes;
    uint32_t rx_errors;
    uint32_t rx_high_water;
    uint32_t overrun;
    uint32_t parity;
    uint32_t framing;
    uint32_t breaks;
    uint32_t noise;
};

struct UartConfig {
    explicit constexpr UartConfig(UartBackend selected) : backend(selected) {}

    UartBackend backend;
    uint8_t consecutive_error_limit = 3;
    uint16_t recovery_interval_ms = 20;
    uint8_t recovery_attempts = 3;
};

inline constexpr size_t uart_tx_capacity = drivers::uart_payload_capacity;

class UartEndpointStorage;
class TxQueue;
struct ServiceEndpoint;
enum class ServiceWork;

class UartEndpoint {
public:
    explicit constexpr UartEndpoint(UartEndpointStorage &storage) : storage_(storage) {}
    UartEndpoint(const UartEndpoint &) = delete;
    UartEndpoint &operator=(const UartEndpoint &) = delete;

    // Lifecycle methods belong to one control thread. recover() returns
    // -EAGAIN when another attempt can be made after the recovery interval.
    int start(UartConfig config);
    int stop();
    int recover();
    EndpointState state() const;
    EndpointState link_state() const { return state(); }
    LinkSnapshot link_snapshot() const;
    void watch_link(LinkWatch &watch);
    void unwatch_link(LinkWatch &watch);

    Submission try_submit(const uint8_t *data, size_t size, TxOptions options = {});
    // Manual mode only. Managed endpoints deliver through TxOptions::receiver.
    bool try_take_completion(TxCompletion &completion);
    // An attached consumer has exclusive access to the FIFO. Claim clears old
    // chunks. Only the matching consumer may read until it detaches.
    int claim_rx(k_sem &notification);
    void release_rx(k_sem &notification);
    bool try_receive(UartChunk &chunk, const k_sem *consumer = nullptr);
    UartStats snapshot_stats() const;

private:
    friend struct ServiceEndpoint;
    ServiceWork service();
    TxQueue &tx_queue();
    UartEndpointStorage &storage_;
};

} // namespace robot::communication
