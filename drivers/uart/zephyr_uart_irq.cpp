#include "drivers/uart/zephyr_uart.hpp"

#include <errno.h>
#include <zephyr/drivers/uart.h>

namespace robot::drivers {

void ZephyrUart::on_interrupt(const device *port, void *context)
{
    auto &driver = *static_cast<ZephyrUart *>(context);
    if (uart_irq_update(port) <= 0) {
        return;
    }
    const int errors = uart_err_check(port);
    if (errors > 0) {
        driver.fault_(driver.receive_context_, rx_fault(errors));
    }
    if (uart_irq_rx_ready(port) > 0) {
        driver.receive_fifo(errors > 0);
    }
    if (uart_irq_tx_ready(port) > 0 && driver.tx_remaining_ != 0) {
        driver.send_fifo();
    }
}

int ZephyrUart::start_interrupt()
{
    const int status = uart_irq_callback_user_data_set(port_, on_interrupt, this);
    if (status != 0) {
        return status;
    }
    // Discard residual hardware RX before enabling the interrupts.
    uint8_t discard;
    for (unsigned i = 0; i < 1024; ++i) {
        if (uart_poll_in(port_, &discard) != 0) {
            break;
        }
    }
    uart_err_check(port_);
    uart_irq_err_enable(port_);
    uart_irq_rx_enable(port_);
    return 0;
}

int ZephyrUart::stop_interrupt()
{
    uart_irq_rx_disable(port_);
    uart_irq_tx_disable(port_);
    uart_irq_err_disable(port_);
    const int status = uart_irq_callback_user_data_set(port_, nullptr, nullptr);
    if (status == 0) {
        tx_remaining_ = 0;
    }
    return status;
}

int ZephyrUart::send_interrupt(const uint8_t *data, size_t size)
{
    tx_data_ = data;
    tx_remaining_ = size;
    uart_irq_tx_enable(port_);
    return 0;
}

void ZephyrUart::send_fifo()
{
    const int written = uart_fifo_fill(port_, tx_data_, tx_remaining_);
    if (written > 0) {
        tx_data_ += written;
        tx_remaining_ -= written;
    }
    if (written <= 0 || tx_remaining_ == 0) {
        uart_irq_tx_disable(port_);
        tx_remaining_ = 0;
        const auto result = written > 0 ? UartTxResult{UartTxOutcome::fifo_submitted, 0}
                                        : UartTxResult{UartTxOutcome::failed,
                                                       written < 0 ? written : -EIO};
        tx_done_(tx_context_, result);
    }
}

void ZephyrUart::receive_fifo(bool discard)
{
    uint8_t bytes[32];
    int received;
    do {
        received = uart_fifo_read(port_, bytes, sizeof(bytes));
        if (received < 0) {
            fault_(receive_context_, rx_fault(received));
        } else if (received > 0) {
            receive_(receive_context_, bytes, received, discard);
        }
    } while (received == sizeof(bytes));
}

} // namespace robot::drivers
