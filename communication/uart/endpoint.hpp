#pragma once

#include "communication/submit_result.hpp"

#include <stddef.h>
#include <stdint.h>

namespace robot::communication {

struct UartChunk {
    // Reset stream framing before consuming a chunk from a new generation.
    uint32_t generation;
    uint8_t size;
    uint8_t data[32];
};

struct UartStats {
    uint32_t rx_dropped_bytes;
    uint32_t rx_errors;
    uint32_t tx_fifo_submitted;
    uint32_t tx_failed;
};

inline constexpr size_t uart_tx_capacity = 128;

// Nonblocking thread APIs. A send copies the entire buffer or admits none of it.
SubmitResult try_send_uart(const uint8_t *data, size_t size);
bool try_receive_uart(UartChunk &chunk);
UartStats uart_stats();

} // namespace robot::communication
