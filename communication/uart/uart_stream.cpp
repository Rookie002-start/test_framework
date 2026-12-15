#include "communication/uart/endpoint.hpp"
#include "communication/uart/setup.hpp"
#include "drivers/uart/zephyr_uart.hpp"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

namespace robot::communication {
namespace {

K_MSGQ_DEFINE(uart_rx, sizeof(UartChunk), CONFIG_ROBOT_UART_RX_QUEUE_DEPTH, alignof(UartChunk));
drivers::ZephyrUart *uart_port;
uint32_t rx_generation;
atomic_t rx_dropped_bytes;
atomic_t rx_errors;
atomic_t tx_fifo_submitted;
atomic_t tx_failed;

k_spinlock tx_lock;
uint8_t tx_data[uart_tx_capacity];
size_t tx_size;
size_t tx_offset;

void receive_fifo(drivers::ZephyrUart &port, bool ready, bool discard)
{
    if (discard) {
        ++rx_generation;
        atomic_inc(&rx_errors);
    }
    if (!ready) {
        return;
    }

    UartChunk chunk{};
    int received;
    do {
        received = port.read_fifo(chunk.data, sizeof(chunk.data));
        if (received <= 0) {
            if (received < 0) {
                ++rx_generation;
                atomic_inc(&rx_errors);
            }
            return;
        }
        chunk.size = static_cast<uint8_t>(received);
        chunk.generation = rx_generation;
        if (discard || k_msgq_put(&uart_rx, &chunk, K_NO_WAIT) != 0) {
            atomic_add(&rx_dropped_bytes, received);
            ++rx_generation;
        }
    } while (received == sizeof(chunk.data));
}

void send_fifo(drivers::ZephyrUart &port)
{
    const auto key = k_spin_lock(&tx_lock);
    if (tx_offset < tx_size) {
        const int written = port.write_fifo(tx_data + tx_offset, tx_size - tx_offset);
        if (written > 0) {
            tx_offset += static_cast<size_t>(written);
        } else {
            atomic_inc(&tx_failed);
            tx_size = 0;
        }
    }
    if (tx_offset >= tx_size) {
        port.set_tx_interrupt(false);
        if (tx_size != 0) {
            atomic_inc(&tx_fifo_submitted);
        }
        tx_size = 0;
        tx_offset = 0;
    }
    k_spin_unlock(&tx_lock, key);
}

} // namespace

int start_uart(drivers::ZephyrUart &port)
{
    if (uart_port != nullptr) {
        return -EALREADY;
    }
    const int status = port.start(receive_fifo, send_fifo);
    if (status == 0) {
        uart_port = &port;
    }
    return status;
}

SubmitResult try_send_uart(const uint8_t *data, size_t size)
{
    if (data == nullptr || size == 0 || size > uart_tx_capacity) {
        return SubmitResult::invalid;
    }
    if (uart_port == nullptr) {
        return SubmitResult::unavailable;
    }

    const auto key = k_spin_lock(&tx_lock);
    if (tx_size != 0) {
        k_spin_unlock(&tx_lock, key);
        return SubmitResult::busy;
    }
    memcpy(tx_data, data, size);
    tx_size = size;
    uart_port->set_tx_interrupt(true);
    k_spin_unlock(&tx_lock, key);
    return SubmitResult::accepted;
}

bool try_receive_uart(UartChunk &chunk)
{
    return k_msgq_get(&uart_rx, &chunk, K_NO_WAIT) == 0;
}

UartStats uart_stats()
{
    return {static_cast<uint32_t>(atomic_get(&rx_dropped_bytes)),
            static_cast<uint32_t>(atomic_get(&rx_errors)),
            static_cast<uint32_t>(atomic_get(&tx_fifo_submitted)),
            static_cast<uint32_t>(atomic_get(&tx_failed))};
}

} // namespace robot::communication
