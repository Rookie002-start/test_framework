#include "communication/endpoint_storage.hpp"

#include <string.h>

namespace robot::communication {
namespace {

bool expired(uint64_t expires_at_us, uint64_t now)
{
    return expires_at_us != 0 && now >= expires_at_us;
}

} // namespace

uint64_t monotonic_us()
{
    return k_ticks_to_us_floor64(k_uptime_ticks());
}

void TxQueue::List::push(Slot &slot)
{
    slot.next = nullptr;
    if (tail == nullptr) {
        head = &slot;
    } else {
        tail->next = &slot;
    }
    tail = &slot;
    ++size;
}

TxQueue::Slot *TxQueue::List::pop()
{
    Slot *slot = head;
    if (slot != nullptr) {
        head = slot->next;
        if (head == nullptr) {
            tail = nullptr;
        }
        --size;
    }
    return slot;
}

void TxQueue::init(Slot *slots, void *payloads, size_t stride, size_t normal, size_t high)
{
    k_mutex_init(&control);
    k_sem_init(&publishers_finished_, 0, 1);
    auto *bytes = static_cast<unsigned char *>(payloads);
    for (size_t index = 0; index < normal + high; ++index) {
        auto &slot = slots[index];
        slot.owner = this;
        slot.payload = bytes + index * stride;
        free_[index >= normal].push(slot);
    }
}

Submission TxQueue::submit(const void *prefix, size_t prefix_size, TxOptions options,
                           const void *body, size_t body_size)
{
    if (options.priority != TxPriority::normal && options.priority != TxPriority::high) {
        return reject_invalid();
    }
    const size_t priority = priority_index(options.priority);
    auto key = k_spin_lock(&lock_);
    const auto epoch = options.receiver ? atomic_get(&options.receiver->epoch_) : 0;
    if (state_ != EndpointState::running ||
        (options.required_session != 0 && options.required_session != session_) ||
        (options.receiver && (!managed_completions_ || (epoch & 1) == 0))) {
        ++stats_.unavailable;
        k_spin_unlock(&lock_, key);
        return {SubmitResult::unavailable};
    }
    if (expired(options.expires_at_us, monotonic_us())) {
        ++stats_.expired;
        k_spin_unlock(&lock_, key);
        return {SubmitResult::expired};
    }
    Slot *slot = free_[priority].pop();
    if (slot == nullptr) {
        ++stats_.busy;
        k_spin_unlock(&lock_, key);
        return {SubmitResult::busy};
    }
    const uint32_t session = session_;
    ++publishers_;
    k_spin_unlock(&lock_, key);

    memcpy(slot->payload, prefix, prefix_size);
    if (body_size != 0) {
        memcpy(static_cast<unsigned char *>(slot->payload) + prefix_size, body, body_size);
    }

    key = k_spin_lock(&lock_);
    const auto now = monotonic_us();
    Submission result{SubmitResult::unavailable};
    if (state_ != EndpointState::running || session != session_) {
        ++stats_.unavailable;
    } else if (expired(options.expires_at_us, now)) {
        result.result = SubmitResult::expired;
        ++stats_.expired;
    } else {
        result = {SubmitResult::accepted, {session, ++next_sequence_}};
        slot->priority = options.priority;
        slot->expires_at_us = options.expires_at_us;
        slot->binding = {options.receiver, epoch};
        slot->completion = {.ticket = result.ticket, .queued_at_us = now};
        auto &queue = queued_[priority];
        queue.push(*slot);
        auto &peak = priority ? stats_.high_high_water : stats_.normal_high_water;
        if (queue.size > peak) {
            peak = queue.size;
        }
    }
    const bool notify_stop = --publishers_ == 0 && state_ == EndpointState::quiescing;
    if (result.result != SubmitResult::accepted) {
        free_[priority].push(*slot);
    }
    k_spin_unlock(&lock_, key);
    if (notify_stop) {
        k_sem_give(&publishers_finished_);
    }
    if (result.result == SubmitResult::accepted) {
        wake_service();
    }
    return result;
}

Submission TxQueue::reject_invalid()
{
    const auto key = k_spin_lock(&lock_);
    ++stats_.invalid;
    k_spin_unlock(&lock_, key);
    return {SubmitResult::invalid};
}

void TxQueue::manage_completions(bool managed)
{
    const auto key = k_spin_lock(&lock_);
    managed_completions_ = managed;
    k_spin_unlock(&lock_, key);
}

bool TxQueue::take_completion(TxCompletion &completion, TxCompletionBinding *binding)
{
    const auto key = k_spin_lock(&lock_);
    Slot *slot = managed_completions_ == (binding != nullptr) ? completed_.pop() : nullptr;
    if (slot != nullptr) {
        completion = slot->completion;
        if (binding) {
            *binding = slot->binding;
        }
        free_[priority_index(slot->priority)].push(*slot);
    }
    k_spin_unlock(&lock_, key);
    return slot != nullptr;
}

TxStats TxQueue::stats()
{
    const auto key = k_spin_lock(&lock_);
    const auto snapshot = stats_;
    k_spin_unlock(&lock_, key);
    return snapshot;
}

EndpointState TxQueue::state()
{
    const auto key = k_spin_lock(&lock_);
    const auto state = state_;
    k_spin_unlock(&lock_, key);
    return state;
}

uint32_t TxQueue::session()
{
    const auto key = k_spin_lock(&lock_);
    const auto session = session_;
    k_spin_unlock(&lock_, key);
    return session;
}

LinkSnapshot TxQueue::link_snapshot()
{
    const auto key = k_spin_lock(&lock_);
    const LinkSnapshot result{state_, session_, faults_};
    k_spin_unlock(&lock_, key);
    return result;
}

void TxQueue::watch_link(LinkWatch &watch)
{
    const auto key = k_spin_lock(&lock_);
    for (auto *item = watches_; item; item = item->next_) {
        if (item == &watch) {
            k_spin_unlock(&lock_, key);
            return;
        }
    }
    watch.next_ = watches_;
    watches_ = &watch;
    k_sem_give(&watch.notification_);
    k_spin_unlock(&lock_, key);
}

void TxQueue::unwatch_link(LinkWatch &watch)
{
    const auto key = k_spin_lock(&lock_);
    auto **link = &watches_;
    while (*link && *link != &watch) {
        link = &(*link)->next_;
    }
    if (*link) {
        *link = watch.next_;
        watch.next_ = nullptr;
    }
    k_spin_unlock(&lock_, key);
}

void TxQueue::notify_link()
{
    for (auto *watch = watches_; watch; watch = watch->next_) {
        k_sem_give(&watch->notification_);
    }
}

void TxQueue::set_state(EndpointState state)
{
    const auto key = k_spin_lock(&lock_);
    if (state_ != state) {
        state_ = state;
        notify_link();
    }
    k_spin_unlock(&lock_, key);
    wake_service();
}

void TxQueue::open_session()
{
    const auto key = k_spin_lock(&lock_);
    ++session_;
    high_streak_ = 0;
    state_ = EndpointState::running;
    notify_link();
    k_spin_unlock(&lock_, key);
    wake_service();
}

void TxQueue::link_fault(int status)
{
    const auto key = k_spin_lock(&lock_);
    if (state_ == EndpointState::running || state_ == EndpointState::recovering) {
        const bool changed = state_ != EndpointState::recovering;
        state_ = EndpointState::recovering;
        ++faults_;
        error(status, monotonic_us());
        if (changed) {
            notify_link();
        }
    }
    k_spin_unlock(&lock_, key);
    wake_service();
}

uint32_t TxQueue::fault_count()
{
    const auto key = k_spin_lock(&lock_);
    const auto faults = faults_;
    k_spin_unlock(&lock_, key);
    return faults;
}

bool TxQueue::resume(uint32_t fault_count)
{
    const auto key = k_spin_lock(&lock_);
    const bool ready = faults_ == fault_count && publishers_ == 0 && active_ == nullptr &&
                       state_ == EndpointState::recovering;
    if (ready) {
        ++session_;
        high_streak_ = 0;
        state_ = EndpointState::running;
        ++stats_.recoveries;
        notify_link();
    }
    k_spin_unlock(&lock_, key);
    return ready;
}

void TxQueue::record_recovery()
{
    const auto key = k_spin_lock(&lock_);
    ++stats_.recoveries;
    k_spin_unlock(&lock_, key);
}

void TxQueue::error(int status, uint64_t now)
{
    stats_.last_error = status;
    stats_.last_error_at_us = now;
}

void TxQueue::record_error(int status)
{
    const auto key = k_spin_lock(&lock_);
    error(status, monotonic_us());
    k_spin_unlock(&lock_, key);
}

bool TxQueue::wait_for_publishers()
{
    const auto deadline = sys_timepoint_calc(K_MSEC(CONFIG_ROBOT_STOP_TIMEOUT_MS));
    for (;;) {
        const auto key = k_spin_lock(&lock_);
        const bool idle = publishers_ == 0;
        k_spin_unlock(&lock_, key);
        if (idle) {
            return true;
        }
        if (k_sem_take(&publishers_finished_, sys_timepoint_timeout(deadline)) != 0) {
            return false;
        }
    }
}

void TxQueue::finish(Slot &slot, TxOutcome outcome, int status, uint64_t now)
{
    slot.completion.outcome = outcome;
    slot.completion.backend_status = status;
    slot.completion.completed_at_us = now;
    completed_.push(slot);
    switch (outcome) {
    case TxOutcome::sent: ++stats_.sent; break;
    case TxOutcome::fifo_submitted: ++stats_.fifo_submitted; break;
    case TxOutcome::expired: ++stats_.expired; break;
    case TxOutcome::cancelled: ++stats_.cancelled; break;
    case TxOutcome::failed: ++stats_.failed; error(status, now); break;
    case TxOutcome::unknown: ++stats_.unknown; error(status, now); break;
    }
}

void TxQueue::complete(Slot &slot, TxOutcome outcome, int status)
{
    auto &queue = *slot.owner;
    const auto now = monotonic_us();
    const auto key = k_spin_lock(&queue.lock_);
    if (queue.active_ == &slot && slot.completion.ticket.session == queue.session_) {
        if (queue.dispatching_) {
            if (!queue.callback_completed_) {
                slot.completion.outcome = outcome;
                slot.completion.backend_status = status;
                slot.completion.completed_at_us = now;
                queue.callback_completed_ = true;
            }
        } else {
            queue.active_ = nullptr;
            queue.finish(slot, outcome, status, now);
        }
    }
    k_spin_unlock(&queue.lock_, key);
    wake_service();
}

bool TxQueue::in_flight()
{
    const auto key = k_spin_lock(&lock_);
    const bool active = active_ != nullptr;
    k_spin_unlock(&lock_, key);
    return active;
}

void TxQueue::cancel_queued(int status)
{
    bool cancelled = false;
    for (auto &queue : queued_) {
        for (;;) {
            const auto key = k_spin_lock(&lock_);
            Slot *slot = queue.pop();
            if (slot != nullptr) {
                finish(*slot, TxOutcome::cancelled, status, monotonic_us());
                cancelled = true;
            }
            retry_ = nullptr;
            k_spin_unlock(&lock_, key);
            if (slot == nullptr) {
                break;
            }
        }
    }
    if (cancelled) {
        wake_service();
    }
}

void TxQueue::finish_stopped(TxOutcome outcome, int status)
{
    const auto key = k_spin_lock(&lock_);
    if (active_ != nullptr) {
        finish(*active_, outcome, status, monotonic_us());
        active_ = nullptr;
    }
    state_ = EndpointState::stopped;
    notify_link();
    k_spin_unlock(&lock_, key);
    wake_service();
}

void TxQueue::settle_faulted()
{
    const auto key = k_spin_lock(&lock_);
    if (state_ == EndpointState::faulted && active_ != nullptr && !dispatching_) {
        // Delivery can no longer be established. No slots can be reused by
        // publishers until stop retires the driver and a new session opens.
        finish(*active_, TxOutcome::unknown, stats_.last_error, monotonic_us());
        active_ = nullptr;
    }
    k_spin_unlock(&lock_, key);
}

ServiceWork TxQueue::service(void *endpoint, Send send)
{
    auto key = k_spin_lock(&lock_);
    if (state_ != EndpointState::running) {
        k_spin_unlock(&lock_, key);
        return ServiceWork::idle;
    }

    const auto now = monotonic_us();
    bool removed_expired = false;
    for (auto &queue : queued_) {
        if (queue.head != nullptr && expired(queue.head->expires_at_us, now)) {
            Slot *slot = queue.pop();
            if (retry_ == slot) {
                retry_ = nullptr;
            }
            finish(*slot, TxOutcome::expired, -ETIMEDOUT, now);
            removed_expired = true;
        }
    }
    const bool queued = queued_[0].head != nullptr || queued_[1].head != nullptr;
    if (!queued || active_ != nullptr || removed_expired) {
        k_spin_unlock(&lock_, key);
        if (!queued) {
            return ServiceWork::idle;
        }
        return removed_expired ? ServiceWork::ready : ServiceWork::retry;
    }

    const size_t priority = retry_ != nullptr
                                ? priority_index(retry_->priority)
                                : queued_[1].head != nullptr &&
                                      (high_streak_ < 3 || queued_[0].head == nullptr);
    auto &queue = queued_[priority];
    Slot *slot = queue.head;
    active_ = slot;
    dispatching_ = true;
    callback_completed_ = false;
    k_spin_unlock(&lock_, key);

    bool closed = state() != EndpointState::running;
    const auto offered = monotonic_us();
    const bool past_deadline = expired(slot->expires_at_us, offered);
    int status = -ECANCELED;
    if (auto *receiver = slot->binding.receiver) {
        ControlLock receiver_lock(receiver->gate_, K_FOREVER);
        closed |= atomic_get(&receiver->epoch_) != slot->binding.epoch;
        if (!closed) {
            status = past_deadline ? -ETIMEDOUT : send(endpoint, *slot);
        }
    } else if (!closed) {
        status = past_deadline ? -ETIMEDOUT : send(endpoint, *slot);
    }

    key = k_spin_lock(&lock_);
    dispatching_ = false;
    if (status == -EAGAIN && !callback_completed_) {
        active_ = nullptr;
        retry_ = slot;
        k_spin_unlock(&lock_, key);
        return ServiceWork::retry;
    }
    queue.pop();
    retry_ = nullptr;
    if (!past_deadline && !closed) {
        if (priority == 0) {
            high_streak_ = 0;
        } else if (high_streak_ < 3) {
            ++high_streak_;
        }
    }
    if (status == 0 || callback_completed_) {
        slot->completion.submitted_at_us = offered;
    }
    if (callback_completed_) {
        const auto result = slot->completion;
        finish(*slot, result.outcome, result.backend_status, result.completed_at_us);
        active_ = nullptr;
    } else if (status != 0) {
        auto outcome = closed ? TxOutcome::cancelled : TxOutcome::failed;
        if (!closed && past_deadline) {
            outcome = TxOutcome::expired;
        }
        finish(*slot, outcome, status, monotonic_us());
        active_ = nullptr;
    }
    k_spin_unlock(&lock_, key);
    return ServiceWork::ready;
}

} // namespace robot::communication
