#include "communication/uart/setup.hpp"

#include <string.h>

namespace robot::communication {

void UartEndpointStorage::receive_fault(void *context, drivers::UartRxFault error)
{
    auto &s = *static_cast<UartEndpointStorage *>(context);
    if (s.tx_.state() != EndpointState::running) {
        return;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    ++s.generation_;
    ++s.stats_.rx_errors;
    s.stats_.overrun += (error.flags & drivers::uart_overrun) != 0;
    s.stats_.parity += (error.flags & drivers::uart_parity) != 0;
    s.stats_.framing += (error.flags & drivers::uart_framing) != 0;
    s.stats_.breaks += (error.flags & drivers::uart_break) != 0;
    s.stats_.noise += (error.flags & drivers::uart_noise) != 0;
    const bool reset = error.halted || ++s.consecutive_errors_ >= s.config_.consecutive_error_limit;
    k_spin_unlock(&s.rx_lock_, key);
    if (reset) {
        s.tx_.link_fault(error.status);
    } else {
        s.tx_.record_error(error.status);
    }
}

void UartEndpointStorage::receive(void *context, const uint8_t *data, size_t size, bool discard)
{
    auto &s = *static_cast<UartEndpointStorage *>(context);
    UartChunk chunk{};
    chunk.session = s.tx_.session();
    while (size != 0) {
        chunk.received_at_us = monotonic_us();
        chunk.size = size < sizeof(chunk.data) ? size : sizeof(chunk.data);
        memcpy(chunk.data, data, chunk.size);
        auto key = k_spin_lock(&s.rx_lock_);
        chunk.generation = s.generation_;
        chunk.sequence = ++s.sequence_;
        const bool admitted = !discard && s.tx_.state() == EndpointState::running &&
                              s.rx_.push(chunk);
        const auto used = s.rx_.used();
        if (admitted) {
            s.consecutive_errors_ = 0;
            if (s.rx_consumer_) {
                k_sem_give(s.rx_consumer_);
            }
        } else {
            s.stats_.rx_dropped_bytes += chunk.size;
            ++s.generation_;
        }
        if (used > s.stats_.rx_high_water) {
            s.stats_.rx_high_water = used;
        }
        k_spin_unlock(&s.rx_lock_, key);
        data += chunk.size;
        size -= chunk.size;
    }
}

int UartEndpointStorage::start_driver()
{
    const auto key = k_spin_lock(&rx_lock_);
    rx_.clear();
    ++generation_;
    sequence_ = 0;
    consecutive_errors_ = 0;
    k_spin_unlock(&rx_lock_, key);
    const int status = driver_.start(config_.backend, receive, receive_fault, this);
    if (status == 0) {
        tx_.open_session();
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
        const auto key = k_spin_lock(&rx_lock_);
        rx_.clear();
        k_spin_unlock(&rx_lock_, key);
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

LinkSnapshot UartEndpoint::link_snapshot() const { return storage_.tx_.link_snapshot(); }
void UartEndpoint::watch_link(LinkWatch &watch) { storage_.tx_.watch_link(watch); }
void UartEndpoint::unwatch_link(LinkWatch &watch) { storage_.tx_.unwatch_link(watch); }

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

TxQueue &UartEndpoint::tx_queue() { return storage_.tx_; }

int UartEndpoint::claim_rx(k_sem &notification)
{
    auto &s = storage_;
    const auto key = k_spin_lock(&s.rx_lock_);
    int status = 0;
    if (state() != EndpointState::running) {
        status = -ENETDOWN;
    } else if (s.rx_consumer_) {
        status = -EBUSY;
    } else {
        s.rx_.clear();
        ++s.generation_;
        s.rx_consumer_ = &notification;
    }
    k_spin_unlock(&s.rx_lock_, key);
    return status;
}

void UartEndpoint::release_rx(k_sem &notification)
{
    auto &s = storage_;
    const auto key = k_spin_lock(&s.rx_lock_);
    if (s.rx_consumer_ == &notification) {
        s.rx_consumer_ = nullptr;
        s.rx_.clear();
        ++s.generation_;
    }
    k_spin_unlock(&s.rx_lock_, key);
}

bool UartEndpoint::try_receive(UartChunk &chunk, const k_sem *consumer)
{
    auto &s = storage_;
    const auto key = k_spin_lock(&s.rx_lock_);
    const auto link = s.tx_.link_snapshot();
    const bool available = s.rx_consumer_ == consumer && link.state == EndpointState::running &&
                           s.rx_.pop(chunk) && chunk.session == link.session;
    k_spin_unlock(&s.rx_lock_, key);
    return available;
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
    return s.driver_.try_send(payload.data, payload.size, [](void *arg, drivers::UartTxResult result) {
        TxOutcome outcome = TxOutcome::failed;
        switch (result.outcome) {
        case drivers::UartTxOutcome::fifo_submitted: outcome = TxOutcome::fifo_submitted; break;
        case drivers::UartTxOutcome::sent: outcome = TxOutcome::sent; break;
        case drivers::UartTxOutcome::cancelled: outcome = TxOutcome::cancelled; break;
        case drivers::UartTxOutcome::failed: break;
        }
        TxQueue::complete(*static_cast<TxQueue::Slot *>(arg), outcome, result.status);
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
