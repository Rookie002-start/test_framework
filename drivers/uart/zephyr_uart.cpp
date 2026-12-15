#include "drivers/uart/zephyr_uart.hpp"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>

namespace robot::drivers {

void ZephyrUart::on_interrupt(const device *port, void *context)
{
    auto &driver = *static_cast<ZephyrUart *>(context);
    if (uart_irq_update(port) <= 0) {
        return;
    }

    const bool error = uart_err_check(port) > 0;
    const bool ready = uart_irq_rx_ready(port) > 0;
    if (ready || error) {
        driver.receive_(driver, ready, error);
    }
    if (uart_irq_tx_ready(port) > 0) {
        driver.transmit_(driver);
    }
}

int ZephyrUart::start(ReceiveReady receive, TransmitReady transmit)
{
    if (started_) {
        return -EALREADY;
    }
    if (port_ == nullptr || !device_is_ready(port_)) {
        return -ENODEV;
    }
    if (receive == nullptr || transmit == nullptr) {
        return -EINVAL;
    }

    receive_ = receive;
    transmit_ = transmit;
    const int status = uart_irq_callback_user_data_set(port_, on_interrupt, this);
    if (status != 0) {
        return status;
    }
    started_ = true;
    uart_irq_err_enable(port_);
    uart_irq_rx_enable(port_);
    return 0;
}

int ZephyrUart::read_fifo(uint8_t *data, size_t size)
{
    return uart_fifo_read(port_, data, size);
}

int ZephyrUart::write_fifo(const uint8_t *data, size_t size)
{
    return uart_fifo_fill(port_, data, size);
}

void ZephyrUart::set_tx_interrupt(bool enabled)
{
    if (enabled) {
        uart_irq_tx_enable(port_);
    } else {
        uart_irq_tx_disable(port_);
    }
}

} // namespace robot::drivers
