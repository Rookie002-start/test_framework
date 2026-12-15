#pragma once

#include "communication/endpoint_storage.hpp"
#include "communication/uart/endpoint.hpp"
#include "drivers/uart/zephyr_uart.hpp"

namespace robot::communication {

struct UartPayload {
    size_t size;
    uint8_t data[uart_tx_capacity];
};

class UartEndpointStorage {
public:
    template<size_t Normal, size_t High, size_t Depth>
    UartEndpointStorage(drivers::ZephyrUart &driver, TxStorage<UartPayload, Normal, High> &tx,
                        UartChunk (&buffer)[Depth])
        : driver_(driver), tx_(tx), rx_(buffer) {}
    UartEndpointStorage(const UartEndpointStorage &) = delete;

private:
    friend class UartEndpoint;

    static void receive(void *context, drivers::ZephyrUart &port, bool ready, int errors);
    static int send(void *context, TxQueue::Slot &slot);
    void receive_error(int errors);
    int start_driver();
    int stop_driver();
    int fault(int status);

    drivers::ZephyrUart &driver_;
    TxQueue &tx_;
    RxQueue<UartChunk> rx_;
    UartConfig config_{};
    k_spinlock rx_lock_{};
    UartStats stats_{};
    uint32_t generation_{};
    uint32_t sequence_{};
    uint8_t consecutive_errors_{};
    uint8_t attempts_{};
    uint64_t next_attempt_us_{};
};

} // namespace robot::communication
