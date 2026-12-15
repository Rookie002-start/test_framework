#include "drivers/uart/zephyr_uart.hpp"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

#ifdef CONFIG_UART_STM32
#include <stm32_ll_usart.h>
#endif

#if defined(CONFIG_DMA) && defined(CONFIG_UART_STM32)
// DEVICE_API_IS refers to the globally linked iterable-section symbols.
static bool is_dma_controller(const device *controller)
{
    return controller != nullptr && DEVICE_API_IS(dma, controller);
}
#endif

namespace robot::drivers {

int ZephyrUart::check_async_dma() const
{
    const auto *api = DEVICE_API_GET(uart, port_);
    if (api == nullptr || api->callback_set == nullptr ||
        api->tx == nullptr || api->tx_abort == nullptr || api->rx_enable == nullptr ||
        api->rx_disable == nullptr || api->rx_buf_rsp == nullptr || dma_.buffers == nullptr) {
        return -ENOTSUP;
    }
#if defined(ROBOT_TEST_UART_ASYNC_EMULATOR) && defined(CONFIG_UART_EMUL) && defined(CONFIG_ZTEST)
    // Native tests exercise the real Async API with emulated transfers.
    if (platform_ == UartPlatform::cooperative_emulator) {
        return 0;
    }
#endif
#if defined(CONFIG_DMA) && defined(CONFIG_UART_STM32)
    if (platform_ == UartPlatform::stm32 && dma_.uart_registers != 0 &&
        is_dma_controller(dma_.tx_controller) &&
        is_dma_controller(dma_.rx_controller)) {
        return device_is_ready(dma_.tx_controller) && device_is_ready(dma_.rx_controller)
                   ? 0 : -ENODEV;
    }
#endif
    return -ENOTSUP;
}

int ZephyrUart::start_async()
{
    int status = check_async_dma();
    if (status != 0) {
        return status;
    }
    status = uart_callback_set(port_, on_async, this);
    if (status != 0) {
        return status;
    }

    auto &first = dma_.buffers->rx[0];
    rx_owned_[0] = true;
    rx_offset_[0] = 0;
    rx_disabled_ = false;
    async_stopping_ = false;
    async_rx_faulted_ = false;
    async_tx_draining_ = false;
    // STM32 can publish RX data on IDLE immediately. The emulator needs a
    // finite interval to simulate reception ending before the buffer fills.
    const int32_t timeout = platform_ == UartPlatform::stm32 ? 0 : 1000;
    status = uart_rx_enable(port_, first, sizeof(first), timeout);
    if (status == 0 && !async_rx_faulted_) {
        return 0;
    }

    if (status != 0) {
        // A failed enable did not transfer ownership of the initial buffer.
        rx_owned_[0] = false;
        rx_disabled_ = true;
    }
    const int cleanup = stop_async();
    started_ = cleanup != 0;
    return cleanup != 0 ? cleanup : (status != 0 ? status : -EIO);
}

int ZephyrUart::stop_async()
{
    auto key = irq_lock();
    async_stopping_ = true;
    const bool receiving = !rx_disabled_;
    const bool transmitting = async_tx_size_ != 0;
    irq_unlock(key);

    const int rx_status = receiving ? uart_rx_disable(port_) : 0;
    const int tx_status = transmitting ? uart_tx_abort(port_) : 0;
    if (rx_status != 0 && rx_status != -EFAULT) {
        return rx_status;
    }
    if (tx_status != 0 && tx_status != -EFAULT) {
        return tx_status;
    }

    const auto deadline = sys_timepoint_calc(K_MSEC(CONFIG_ROBOT_STOP_TIMEOUT_MS));
    for (;;) {
        key = irq_lock();
        // STM32 and the emulator report -EFAULT when TX is already inactive.
        // A rejected uart_tx may have left a staging buffer quarantined.
        if (tx_status == -EFAULT && async_tx_error_ != 0 && tx_done_ == nullptr) {
            async_tx_size_ = 0;
        }
        const bool idle = rx_disabled_ && !rx_owned_[0] && !rx_owned_[1] &&
                          async_tx_size_ == 0;
        irq_unlock(key);
        if (idle && async_tx_drained()) {
            return uart_callback_set(port_, nullptr, nullptr);
        }
        if (sys_timepoint_expired(deadline)) {
            return -ETIMEDOUT;
        }
        k_sleep(K_TICKS(1));
    }
}

int ZephyrUart::send_async(const uint8_t *data, size_t size)
{
    if (!async_tx_drained()) {
        return -EAGAIN;
    }
    async_tx_draining_ = false;
    auto &buffer = dma_.buffers->tx;
    if (size > sizeof(buffer)) {
        return -EMSGSIZE;
    }
    memcpy(buffer, data, size);
    async_tx_size_ = size;
    async_tx_error_ = 0;
    // Transport expiry limits handoff time. The control path aborts an
    // outstanding transfer at stop, independently of that deadline.
    const int status = uart_tx(port_, buffer, size, SYS_FOREVER_US);
    if (status == 0) {
        return 0;
    }
    if (status == -EBUSY || status == -EAGAIN) {
        async_tx_size_ = 0;
        return -EAGAIN;
    }

    // STM32 can fail DMA setup after recording the attempt. Abort before
    // reuse and detach the request if the backend never acknowledges it.
    async_tx_error_ = status;
    if (async_tx_size_ != 0) {
        const int aborted = uart_tx_abort(port_);
        if (aborted == -EFAULT) {
            async_tx_size_ = 0;
        }
    }
    if (async_tx_size_ != 0) {
        tx_done_ = nullptr;
        fault_(receive_context_, rx_fault(status, true));
    }
    return status;
}

void ZephyrUart::on_async(const device *, uart_event *event, void *context)
{
    static_cast<ZephyrUart *>(context)->async_event(*event);
}

void ZephyrUart::async_event(const uart_event &event)
{
    switch (event.type) {
    case UART_TX_DONE:
    case UART_TX_ABORTED:
        async_tx_complete(event);
        break;
    case UART_RX_RDY:
        async_rx_ready(event);
        break;
    case UART_RX_BUF_REQUEST:
        async_request_buffer();
        break;
    case UART_RX_BUF_RELEASED: {
        const int index = rx_buffer_index(event.data.rx_buf.buf);
        if (index >= 0) {
            rx_owned_[index] = false;
        }
        break;
    }
    case UART_RX_DISABLED:
        rx_disabled_ = true;
#if defined(ROBOT_TEST_UART_ASYNC_EMULATOR) && defined(CONFIG_UART_EMUL) && defined(CONFIG_ZTEST)
        if (platform_ == UartPlatform::cooperative_emulator) {
            // Zephyr 4.4.1 uart_emul_rx_stop() clears the standby pointer
            // without emitting its release event, before posting RX_DISABLED.
            rx_owned_[0] = false;
            rx_owned_[1] = false;
        }
#endif
        if (!async_stopping_ && !async_rx_faulted_) {
            async_rx_faulted_ = true;
            fault_(receive_context_, rx_fault(-EPIPE, true));
        }
        break;
    case UART_RX_STOPPED:
        if (!async_stopping_ && !async_rx_faulted_) {
            async_rx_faulted_ = true;
            fault_(receive_context_, rx_fault(event.data.rx_stop.reason, true));
        }
        break;
    }
}

void ZephyrUart::async_tx_complete(const uart_event &event)
{
    if (async_tx_size_ == 0 || event.data.tx.buf != dma_.buffers->tx) {
        return;
    }
    UartTxResult result{UartTxOutcome::failed, -EIO};
    if (async_tx_error_ != 0) {
        result.status = async_tx_error_;
    } else if (event.type == UART_TX_DONE && event.data.tx.len == async_tx_size_) {
        result = {UartTxOutcome::sent, 0};
    } else if (event.type == UART_TX_ABORTED && async_stopping_) {
        result = {UartTxOutcome::cancelled, -ECANCELED};
    }
    const auto done = tx_done_;
    void *context = tx_context_;
    async_tx_draining_ = event.type == UART_TX_ABORTED && platform_ == UartPlatform::stm32;
#ifdef CONFIG_UART_STM32
    if (async_tx_draining_ && async_tx_error_ != 0 && event.data.tx.len == 0) {
        // DMA setup failed before enabling USART DMA requests. No byte
        // reached the transmitter to set TC after it was cleared.
        LL_USART_DisableIT_TC(reinterpret_cast<USART_TypeDef *>(dma_.uart_registers));
        async_tx_draining_ = false;
    }
#endif
    async_tx_size_ = 0;
    if (done != nullptr) {
        done(context, result);
    }
}

bool ZephyrUart::async_tx_drained() const
{
#ifdef CONFIG_UART_STM32
    if (async_tx_draining_) {
        // In Zephyr 4.4.1 the STM32 abort stops DMA and reports TX_ABORTED
        // before the USART drains. Its TC interrupt can still report TX_DONE.
        // Observe both conditions before allowing this staging buffer into
        // another submission or deregistering the old native callback.
        auto *uart = reinterpret_cast<USART_TypeDef *>(dma_.uart_registers);
        return LL_USART_IsActiveFlag_TC(uart) && !LL_USART_IsEnabledIT_TC(uart);
    }
#endif
    return true;
}

int ZephyrUart::rx_buffer_index(const uint8_t *buffer) const
{
    for (size_t index = 0; index < ARRAY_SIZE(dma_.buffers->rx); ++index) {
        if (dma_.buffers->rx[index] == buffer) {
            return static_cast<int>(index);
        }
    }
    return -1;
}

void ZephyrUart::async_rx_ready(const uart_event &event)
{
    const auto &rx = event.data.rx;
    const int index = rx_buffer_index(rx.buf);
    const size_t capacity = sizeof(dma_.buffers->rx[0]);
    if (index < 0 || !rx_owned_[index] || rx.offset > capacity || rx.len > capacity - rx.offset) {
        if (!async_stopping_ && !async_rx_faulted_) {
            async_rx_faulted_ = true;
            fault_(receive_context_, rx_fault(-EIO, true));
        }
        return;
    }
    const size_t end = rx.offset + rx.len;
    auto &seen = rx_offset_[index];
    const size_t begin = MAX(seen, rx.offset);
    if (begin < end) {
        if (rx.offset > seen && !async_stopping_ && !async_rx_faulted_) {
            fault_(receive_context_, rx_fault(-EOVERFLOW));
        }
        seen = end;
        receive_(receive_context_, rx.buf + begin, end - begin,
                 async_stopping_ || async_rx_faulted_);
    }
}

void ZephyrUart::async_request_buffer()
{
    if (async_stopping_ || async_rx_faulted_) {
        return;
    }
    int status = -ENOBUFS;
    for (size_t index = 0; index < ARRAY_SIZE(dma_.buffers->rx); ++index) {
        if (!rx_owned_[index]) {
            auto &buffer = dma_.buffers->rx[index];
            rx_owned_[index] = true;
            rx_offset_[index] = 0;
            status = uart_rx_buf_rsp(port_, buffer, sizeof(buffer));
            if (status == 0) {
                return;
            }
            rx_owned_[index] = false;
            break;
        }
    }
    async_rx_faulted_ = true;
    fault_(receive_context_, rx_fault(status, true));
}

} // namespace robot::drivers
