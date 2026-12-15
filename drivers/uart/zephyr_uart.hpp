#pragma once

#include "drivers/device_claim.hpp"

#include <stddef.h>
#include <stdint.h>

namespace robot::drivers {

enum class UartBackend { direct_irq, cooperative_emulator };

class ZephyrUart {
public:
    using ReceiveReady = void (*)(void *, ZephyrUart &, bool ready, int errors);
    using TransmitDone = void (*)(void *, int);

    constexpr ZephyrUart(const device *port, UartBackend backend)
        : port_(port), backend_(backend) {}
    ZephyrUart(const ZephyrUart &) = delete;
    ZephyrUart &operator=(const ZephyrUart &) = delete;

    int start(ReceiveReady receive, void *context);
    void enable_rx();
    int stop();
    int try_send(const uint8_t *data, size_t size, TransmitDone done, void *context);
    int read_fifo(uint8_t *data, size_t size);

private:
    static void on_interrupt(const device *, void *context);
    bool can_retire_callbacks() const;
    void send_fifo();

    const device *port_;
    UartBackend backend_;
    DeviceClaim claim_{};
    ReceiveReady receive_{};
    void *receive_context_{};
    // Written by the service before enabling TX IRQ, then owned by that IRQ.
    TransmitDone tx_done_{};
    void *tx_context_{};
    const uint8_t *tx_data_{};
    size_t tx_remaining_{};
    bool started_{};
};

} // namespace robot::drivers
