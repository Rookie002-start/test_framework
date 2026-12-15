#include "drivers/uart/zephyr_uart.hpp"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

namespace robot::drivers {

void ZephyrUart::on_interrupt(const device *port, void *context)
{
    auto &driver = *static_cast<ZephyrUart *>(context);
    if (uart_irq_update(port) <= 0) {
        return;
    }
    const int errors = uart_err_check(port);
    const bool ready = uart_irq_rx_ready(port) > 0;
    if (ready || errors > 0) {
        driver.receive_(driver.receive_context_, driver, ready, errors > 0 ? errors : 0);
    }
    if (uart_irq_tx_ready(port) > 0 && driver.tx_remaining_ != 0) {
        driver.send_fifo();
    }
}

bool ZephyrUart::can_retire_callbacks() const
{
    if (IS_ENABLED(CONFIG_SMP)) {
        return false;
    }
    if (backend_ == UartBackend::direct_irq) {
        return true;
    }
#ifdef CONFIG_UART_EMUL
    // The simulator's work item snapshots its callback and user_data.
    // A cooperative worker above the control thread cannot be suspended there.
    return CONFIG_UART_EMUL_WORK_Q_PRIORITY < 0 &&
           k_thread_priority_get(k_current_get()) > CONFIG_UART_EMUL_WORK_Q_PRIORITY;
#else
    return false;
#endif
}

int ZephyrUart::start(ReceiveReady receive, void *context)
{
    if (started_) {
        return -EALREADY;
    }
    if (port_ == nullptr || !device_is_ready(port_)) {
        return -ENODEV;
    }
    if (!can_retire_callbacks()) {
        return -ENOTSUP;
    }
    if (receive == nullptr) {
        return -EINVAL;
    }
    if (!claim_.acquire(port_)) {
        return -EBUSY;
    }
    receive_ = receive;
    receive_context_ = context;
    const int status = uart_irq_callback_user_data_set(port_, on_interrupt, this);
    if (status != 0) {
        claim_.release();
        return status;
    }
    // Drain residual hardware RX with interrupts still disabled. Bound the
    // work if the peer continues to transmit during a reset.
    uint8_t discard;
    for (unsigned i = 0; i < 1024; ++i) {
        if (uart_poll_in(port_, &discard) != 0) {
            break;
        }
    }
    uart_err_check(port_);
    started_ = true;
    return 0;
}

void ZephyrUart::enable_rx()
{
    uart_irq_err_enable(port_);
    uart_irq_rx_enable(port_);
}

int ZephyrUart::stop()
{
    if (!started_) {
        return 0;
    }
    if (!can_retire_callbacks()) {
        return -ENOTSUP;
    }
    uart_irq_rx_disable(port_);
    uart_irq_tx_disable(port_);
    uart_irq_err_disable(port_);
    const int status = uart_irq_callback_user_data_set(port_, nullptr, nullptr);
    if (status == 0) {
        tx_remaining_ = 0;
        started_ = false;
        claim_.release();
    }
    return status;
}

int ZephyrUart::try_send(const uint8_t *data, size_t size, TransmitDone done, void *context)
{
    if (!started_) {
        return -ENODEV;
    }
    if (data == nullptr || size == 0 || done == nullptr) {
        return -EINVAL;
    }
    tx_data_ = data;
    tx_remaining_ = size;
    tx_done_ = done;
    tx_context_ = context;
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
        tx_done_(tx_context_, written > 0 ? 0 : (written < 0 ? written : -EIO));
    }
}

int ZephyrUart::read_fifo(uint8_t *data, size_t size)
{
    return uart_fifo_read(port_, data, size);
}

} // namespace robot::drivers
