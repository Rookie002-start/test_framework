#pragma once

#include <stddef.h>
#include <stdint.h>

struct device;

namespace robot::drivers {

class ZephyrUart {
public:
    using ReceiveReady = void (*)(ZephyrUart &, bool ready, bool error);
    using TransmitReady = void (*)(ZephyrUart &);

    constexpr explicit ZephyrUart(const device *port) : port_(port) {}
    ZephyrUart(const ZephyrUart &) = delete;
    ZephyrUart &operator=(const ZephyrUart &) = delete;

    int start(ReceiveReady receive, TransmitReady transmit);
    // Use the FIFO from the corresponding ready callback. Drain RX until a short read.
    int read_fifo(uint8_t *data, size_t size);
    int write_fifo(const uint8_t *data, size_t size);
    void set_tx_interrupt(bool enabled);

private:
    static void on_interrupt(const device *, void *context);

    const device *port_;
    ReceiveReady receive_{};
    TransmitReady transmit_{};
    bool started_{};
};

} // namespace robot::drivers
