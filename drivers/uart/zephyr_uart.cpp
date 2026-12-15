#include "drivers/uart/zephyr_uart.hpp"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

namespace robot::drivers {

UartRxFault ZephyrUart::rx_fault(int status, bool halted)
{
    uint32_t flags = 0;
    if (status > 0) {
        if (status & UART_ERROR_OVERRUN) { flags |= uart_overrun; }
        if (status & UART_ERROR_PARITY) { flags |= uart_parity; }
        if (status & UART_ERROR_FRAMING) { flags |= uart_framing; }
        if (status & UART_BREAK) { flags |= uart_break; }
        if (status & UART_ERROR_NOISE) { flags |= uart_noise; }
    }
    return {flags, status < 0 ? status : -EIO, halted};
}

bool ZephyrUart::can_retire_callbacks(UartBackend backend) const
{
    if (IS_ENABLED(CONFIG_SMP)) {
        return false;
    }
    if (platform_ == UartPlatform::stm32) {
        // STM32 UART/DMA interrupts run on this CPU. A UART timeout work
        // handler must also finish before the control thread can run.
        return backend == UartBackend::interrupt ||
               (CONFIG_SYSTEM_WORKQUEUE_PRIORITY < 0 &&
                k_thread_priority_get(k_current_get()) >= CONFIG_SYSTEM_WORKQUEUE_PRIORITY);
    }
#ifdef CONFIG_UART_EMUL
    // The emulator may snapshot its callback before invoking it.
    return CONFIG_UART_EMUL_WORK_Q_PRIORITY < 0 &&
           k_thread_priority_get(k_current_get()) > CONFIG_UART_EMUL_WORK_Q_PRIORITY;
#else
    return false;
#endif
}

int ZephyrUart::start(UartBackend backend, Receive receive, ReceiveFault fault, void *context)
{
    if (started_) {
        return -EALREADY;
    }
    if (port_ == nullptr || !device_is_ready(port_)) {
        return -ENODEV;
    }
    if (!can_retire_callbacks(backend)) {
        return -ENOTSUP;
    }
    if (receive == nullptr || fault == nullptr) {
        return -EINVAL;
    }
    if (!claim_.acquire(port_)) {
        return -EBUSY;
    }
    receive_ = receive;
    fault_ = fault;
    receive_context_ = context;
    backend_ = backend;
    int status = -ENOTSUP;
    switch (backend_) {
    case UartBackend::interrupt:
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
        status = start_interrupt();
#endif
        break;
    case UartBackend::async_dma:
#ifdef CONFIG_UART_ASYNC_API
        status = start_async();
#endif
        break;
    }
    if (status != 0) {
        // An Async startup failure can leave ownership pending if cleanup
        // timed out. stop() must then finish the handoff before reuse.
        if (!started_) {
            claim_.release();
        }
        return status;
    }
    started_ = true;
    return 0;
}

int ZephyrUart::stop()
{
    if (!started_) {
        return 0;
    }
    if (!can_retire_callbacks(backend_)) {
        return -ENOTSUP;
    }
    int status = -ENOTSUP;
    switch (backend_) {
    case UartBackend::interrupt:
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
        status = stop_interrupt();
#endif
        break;
    case UartBackend::async_dma:
#ifdef CONFIG_UART_ASYNC_API
        status = stop_async();
#endif
        break;
    }
    if (status == 0) {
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
    if (tx_remaining_ != 0 || async_tx_size_ != 0) {
        return -EAGAIN;
    }
    tx_done_ = done;
    tx_context_ = context;
    switch (backend_) {
    case UartBackend::interrupt:
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
        return send_interrupt(data, size);
#endif
        break;
    case UartBackend::async_dma:
#ifdef CONFIG_UART_ASYNC_API
        return send_async(data, size);
#endif
        break;
    }
    return -ENOTSUP;
}

} // namespace robot::drivers
