#pragma once

#include "drivers/device_claim.hpp"
#include "drivers/uart/uart_types.hpp"

#include <stddef.h>
#include <stdint.h>

struct uart_event;

namespace robot::drivers {

enum class UartPlatform { stm32, cooperative_emulator };

struct alignas(32) UartDmaBuffers {
    uint8_t rx[2][64];
    uint8_t tx[uart_payload_capacity];
};

struct UartDmaResources {
    const ::device *tx_controller{};
    const ::device *rx_controller{};
    UartDmaBuffers *buffers{};
    uintptr_t uart_registers{};
};

class ZephyrUart {
public:
    // The bytes remain valid only during the callback.
    using Receive = void (*)(void *, const uint8_t *, size_t, bool discard);
    using ReceiveFault = void (*)(void *, UartRxFault);
    using TransmitDone = void (*)(void *, UartTxResult);

    constexpr ZephyrUart(const ::device *port, UartPlatform platform, UartDmaResources dma = {})
        : port_(port), platform_(platform), dma_(dma) {}
    ZephyrUart(const ZephyrUart &) = delete;
    ZephyrUart &operator=(const ZephyrUart &) = delete;

    int start(UartBackend backend, Receive receive, ReceiveFault fault, void *context);
    int stop();
    int try_send(const uint8_t *data, size_t size, TransmitDone done, void *context);

private:
    static void on_interrupt(const ::device *, void *context);
    static UartRxFault rx_fault(int native_status, bool halted = false);
    bool can_retire_callbacks(UartBackend backend) const;
    int start_interrupt();
    int stop_interrupt();
    int send_interrupt(const uint8_t *data, size_t size);
    void receive_fifo(bool discard);
    void send_fifo();

    int check_async_dma() const;
    int start_async();
    int stop_async();
    int send_async(const uint8_t *data, size_t size);
    static void on_async(const ::device *, uart_event *event, void *context);
    void async_event(const uart_event &event);
    void async_tx_complete(const uart_event &event);
    void async_rx_ready(const uart_event &event);
    void async_request_buffer();
    bool async_tx_drained() const;
    int rx_buffer_index(const uint8_t *buffer) const;

    const ::device *port_;
    UartPlatform platform_;
    UartDmaResources dma_;
    UartBackend backend_{UartBackend::interrupt};
    DeviceClaim claim_{};
    Receive receive_{};
    ReceiveFault fault_{};
    void *receive_context_{};
    // Written by the service before enabling TX IRQ, then owned by that IRQ.
    TransmitDone tx_done_{};
    void *tx_context_{};
    const uint8_t *tx_data_{};
    size_t tx_remaining_{};
    bool started_{};
    bool rx_owned_[2]{};
    size_t rx_offset_[2]{};
    bool rx_disabled_{true};
    bool async_stopping_{};
    bool async_rx_faulted_{};
    bool async_tx_draining_{};
    size_t async_tx_size_{};
    int async_tx_error_{};
};

} // namespace robot::drivers
