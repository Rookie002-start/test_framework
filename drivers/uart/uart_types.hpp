#pragma once

#include <stddef.h>
#include <stdint.h>

namespace robot::drivers {

enum class UartBackend { interrupt, async_dma };
inline constexpr size_t uart_payload_capacity = 128;
enum class UartTxOutcome { fifo_submitted, sent, cancelled, failed };

struct UartTxResult {
    UartTxOutcome outcome;
    int status;
};

enum UartError : uint32_t {
    uart_overrun = 1U << 0,
    uart_parity = 1U << 1,
    uart_framing = 1U << 2,
    uart_break = 1U << 3,
    uart_noise = 1U << 4,
};

struct UartRxFault {
    uint32_t flags;
    int status;
    bool halted;
};

} // namespace robot::drivers
