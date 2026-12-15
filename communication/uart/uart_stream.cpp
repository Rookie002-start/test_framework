#include "communication/uart/setup.hpp"

#include <zephyr/drivers/uart.h>

namespace robot::communication {

void UartEndpointStorage::receive_error(int errors)
{
    const auto key = k_spin_lock(&rx_lock_);
    ++generation_;
    ++stats_.rx_errors;
    if (errors > 0) {
        stats_.overrun += (errors & UART_ERROR_OVERRUN) != 0;
        stats_.parity += (errors & UART_ERROR_PARITY) != 0;
        stats_.framing += (errors & UART_ERROR_FRAMING) != 0;
        stats_.breaks += (errors & UART_BREAK) != 0;
        stats_.noise += (errors & UART_ERROR_NOISE) != 0;
    }
    const bool reset = ++consecutive_errors_ >= config_.consecutive_error_limit;
    k_spin_unlock(&rx_lock_, key);
    const int status = errors > 0 ? -EIO : errors;
    if (reset) {
        tx_.link_fault(status);
    } else {
        tx_.record_error(status);
    }
}

void UartEndpointStorage::receive(void *context, drivers::ZephyrUart &port, bool ready, int errors)
{
    auto &s = *static_cast<UartEndpointStorage *>(context);
    const bool running = s.tx_.state() == EndpointState::running;
    if (errors != 0 && running) {
        s.receive_error(errors);
    }
    if (!ready) {
        return;
    }
    UartChunk chunk{};
    chunk.session = s.tx_.session();
    const bool discard = errors != 0 || !running;
    int received;
    do {
        chunk.received_at_us = monotonic_us();
        received = port.read_fifo(chunk.data, sizeof(chunk.data));
        if (received <= 0) {
            if (received < 0 && running) {
                s.receive_error(received);
            }
            return;
        }
        chunk.size = static_cast<uint8_t>(received);
        chunk.generation = s.generation_;
        chunk.sequence = ++s.sequence_;
        const bool admitted = !discard && s.rx_.push(chunk);
        const auto used = s.rx_.used();
        const auto key = k_spin_lock(&s.rx_lock_);
        if (admitted) {
            s.consecutive_errors_ = 0;
        } else {
            s.stats_.rx_dropped_bytes += received;
            ++s.generation_;
        }
        if (used > s.stats_.rx_high_water) {
            s.stats_.rx_high_water = used;
        }
        k_spin_unlock(&s.rx_lock_, key);
    } while (received == sizeof(chunk.data));
}

int UartEndpointStorage::start_driver()
{
    rx_.clear();
    ++generation_;
    sequence_ = 0;
    consecutive_errors_ = 0;
    const int status = driver_.start(receive, this);
    if (status == 0) {
        tx_.open_session();
        driver_.enable_rx();
    }
    return status;
}

int UartEndpointStorage::stop_driver()
{
    tx_.cancel_queued(-ECANCELED);
    if (!tx_.wait_for_publishers()) {
        return -ETIMEDOUT;
    }
    const int status = driver_.stop();
    if (status == 0) {
        rx_.clear();
        // IRQ completion only proves FIFO writes. An interrupted request
        // may already have emitted some bytes on the wire.
        tx_.finish_stopped(TxOutcome::unknown, -ECANCELED);
    }
    return status;
}

int UartEndpointStorage::fault(int status)
{
    tx_.record_error(status);
    tx_.set_state(EndpointState::faulted);
    wake_service();
    return status;
}

int UartEndpoint::start(UartConfig config)
{
    auto &s = storage_;
    ControlLock lock(s.tx_.control, K_MSEC(CONFIG_ROBOT_STOP_TIMEOUT_MS));
    if (!lock) {
        return -ETIMEDOUT;
    }
    if (state() != EndpointState::stopped) {
        return -EALREADY;
    }
    s.tx_.set_state(EndpointState::starting);
    if (config.consecutive_error_limit == 0 || config.recovery_attempts == 0 ||
        config.recovery_interval_ms == 0) {
        return s.fault(-EINVAL);
    }
    s.config_ = config;
    s.attempts_ = 0;
    s.next_attempt_us_ = 0;
    const int status = s.start_driver();
    return status == 0 ? 0 : s.fault(status);
}

int UartEndpoint::stop()
{
    auto &s = storage_;
    if (state() == EndpointState::stopped) {
        return 0;
    }
    s.tx_.set_state(EndpointState::quiescing);
    ControlLock lock(s.tx_.control, K_MSEC(CONFIG_ROBOT_STOP_TIMEOUT_MS));
    if (!lock) {
        return s.fault(-ETIMEDOUT);
    }
    const int status = s.stop_driver();
    return status == 0 ? 0 : s.fault(status);
}

int UartEndpoint::recover()
{
    auto &s = storage_;
    ControlLock lock(s.tx_.control, K_NO_WAIT);
    if (!lock) {
        return -EAGAIN;
    }
    if (state() != EndpointState::recovering) {
        return -EINVAL;
    }
    if (monotonic_us() < s.next_attempt_us_) {
        return -EAGAIN;
    }
    s.tx_.set_state(EndpointState::quiescing);
    int status = s.stop_driver();
    if (status == 0) {
        s.tx_.set_state(EndpointState::starting);
        status = s.start_driver();
    }
    if (status == 0) {
        s.attempts_ = 0;
        s.next_attempt_us_ = 0;
        s.tx_.record_recovery();
        return 0;
    }
    if (++s.attempts_ >= s.config_.recovery_attempts) {
        return s.fault(status);
    }
    s.tx_.record_error(status);
    s.tx_.set_state(EndpointState::recovering);
    s.next_attempt_us_ = monotonic_us() + uint64_t(s.config_.recovery_interval_ms) * 1000;
    return -EAGAIN;
}

EndpointState UartEndpoint::state() const
{
    return storage_.tx_.state();
}

Submission UartEndpoint::try_submit(const uint8_t *data, size_t size, TxOptions options)
{
    if (data == nullptr || size == 0 || size > uart_tx_capacity) {
        return storage_.tx_.reject_invalid();
    }
    static_assert(offsetof(UartPayload, data) == sizeof(size));
    return storage_.tx_.submit(&size, sizeof(size), options, data, size);
}

bool UartEndpoint::try_take_completion(TxCompletion &completion)
{
    return storage_.tx_.take_completion(completion);
}

bool UartEndpoint::try_receive(UartChunk &chunk)
{
    auto &s = storage_;
    return state() == EndpointState::running && s.rx_.pop(chunk) &&
           chunk.session == s.tx_.session();
}

UartStats UartEndpoint::snapshot_stats() const
{
    auto &s = storage_;
    const auto key = k_spin_lock(&s.rx_lock_);
    auto stats = s.stats_;
    k_spin_unlock(&s.rx_lock_, key);
    stats.tx = s.tx_.stats();
    return stats;
}

int UartEndpointStorage::send(void *context, TxQueue::Slot &slot)
{
    auto &s = *static_cast<UartEndpointStorage *>(context);
    const auto &payload = *static_cast<const UartPayload *>(slot.payload);
    return s.driver_.try_send(payload.data, payload.size, [](void *arg, int status) {
        TxQueue::complete(*static_cast<TxQueue::Slot *>(arg),
                          status == 0 ? TxOutcome::fifo_submitted : TxOutcome::failed, status);
    }, &slot);
}

ServiceWork UartEndpoint::service()
{
    auto &s = storage_;
    ControlLock lock(s.tx_.control, K_NO_WAIT);
    if (!lock) {
        return ServiceWork::retry;
    }
    const auto observed = state();
    if (observed == EndpointState::recovering || observed == EndpointState::faulted) {
        s.tx_.cancel_queued(-EIO);
        return ServiceWork::idle;
    }
    return s.tx_.service(&s, UartEndpointStorage::send);
}

} // namespace robot::communication
