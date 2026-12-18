#include "communication/can/setup.hpp"

namespace robot::communication {

extern "C" {
extern const CanRxRegistration _robot_can1_rx_list_start[], _robot_can1_rx_list_end[];
extern const CanRxRegistration _robot_can2_rx_list_start[], _robot_can2_rx_list_end[];
}

struct CanRxRegistry {
    const CanRxRegistration *const first;
    const CanRxRegistration *const last;
    k_mutex &callback_lock;
    atomic_ptr_t owner{};
    atomic_t callback_generation{};

    static void notify(void *, void *, void *);
    const CanRxRegistration *begin() const { return first; }
    const CanRxRegistration *end() const { return last; }
    bool contains(const CanRxRegistration &registration) const
    {
        for (const auto &entry : *this) {
            if (&entry == &registration) {
                return true;
            }
        }
        return false;
    }
};

namespace {

K_MUTEX_DEFINE(can1_callback_lock);
K_MUTEX_DEFINE(can2_callback_lock);

constinit CanRxRegistry registries[]{
    {_robot_can1_rx_list_start, _robot_can1_rx_list_end, can1_callback_lock},
    {_robot_can2_rx_list_start, _robot_can2_rx_list_end, can2_callback_lock},
};

struct CanRxNotification {
    CanRxRegistry *registry;
    atomic_val_t generation;
    CanFrame frame;
};

K_MSGQ_DEFINE(can_rx_notifications, sizeof(CanRxNotification),
              CONFIG_ROBOT_CAN_CALLBACK_QUEUE_DEPTH, alignof(CanRxNotification));
K_THREAD_DEFINE(can_rx_notifier, CONFIG_ROBOT_CAN_CALLBACK_STACK_SIZE, CanRxRegistry::notify,
                nullptr, nullptr, nullptr, K_PRIO_PREEMPT(CONFIG_NUM_PREEMPT_PRIORITIES - 1), 0, 0);

bool usable(CanState state)
{
    return state == CanState::active || state == CanState::warning || state == CanState::passive;
}

} // namespace

void CanRxRegistry::notify(void *, void *, void *)
{
    CanRxNotification pending{};
    for (;;) {
        k_msgq_get(&can_rx_notifications, &pending, K_FOREVER);
        auto &registry = *pending.registry;
        // Hold the lifecycle gate across user code so a successful stop can
        // retire the owner and its user_data. No receive-side locks are held.
        ControlLock lock(registry.callback_lock, K_FOREVER);
        if (pending.generation != atomic_get(&registry.callback_generation)) {
            continue;
        }
        const auto *storage = static_cast<CanEndpointStorage *>(atomic_ptr_get(&registry.owner));
        if (storage == nullptr) {
            continue;
        }
        for (const auto &entry : registry) {
            if (storage->tx_.state() != EndpointState::running) {
                break;
            }
            if (entry.callback && entry.matches(pending.frame)) {
                entry.callback(pending.frame, entry.user_data);
            }
        }
    }
}

CanEndpointStorage::CanEndpointStorage(drivers::ZephyrCan &driver, TxQueue &tx, CanBus bus)
    : driver_(driver), tx_(tx), registry_(registries[static_cast<size_t>(bus)])
{
}

void CanEndpointStorage::receive(void *context, const CanFrame *frame)
{
    auto &s = *static_cast<CanEndpointStorage *>(context);
    if (s.tx_.state() != EndpointState::running) {
        return;
    }
    const uint32_t session = s.tx_.session();
    auto key = k_spin_lock(&s.rx_lock_);
    const uint32_t sequence = ++s.rx_sequence_;
    if (frame == nullptr) {
        ++s.stats_.rx_invalid;
        ++s.stats_.rx_dropped;
        k_spin_unlock(&s.rx_lock_, key);
        return;
    }
    CanFrame sample = *frame;
    sample.session = session;
    sample.sequence = sequence;
    // Deliver the direct routes while serialized with bind/unbind and other
    // RX producers. No queue or deferred notification is involved.
    if (s.tx_.state() == EndpointState::running && s.tx_.session() == session) {
        for (const auto &entry : s.registry_) {
            if (entry.direct && entry.direct->callback && entry.matches(sample)) {
                entry.direct->callback(sample, entry.direct->context);
            }
        }
    }
    k_spin_unlock(&s.rx_lock_, key);
    bool notify = false;
    // Every matching registration gets the same sample and sequence number.
    for (const auto &entry : s.registry_) {
        if (!entry.matches(sample)) {
            continue;
        }
        notify |= entry.callback != nullptr;
        if (entry.route == nullptr) {
            continue;
        }
        auto &route = *entry.route;
        if (route.latest_only_) {
            key = k_spin_lock(&s.rx_lock_);
            if (route.has_latest_) {
                ++route.stats_.overwritten;
                ++s.stats_.latest_overwritten;
            }
            route.latest_ = sample;
            route.has_latest_ = true;
            if (route.notification_) {
                k_sem_give(route.notification_);
            }
            k_spin_unlock(&s.rx_lock_, key);
            continue;
        }
        const bool received = route.fifo_.push(sample);
        const auto used = route.fifo_.used();
        key = k_spin_lock(&s.rx_lock_);
        if (!received) {
            ++route.stats_.dropped;
            ++s.stats_.rx_dropped;
        }
        if (used > route.stats_.high_water) {
            route.stats_.high_water = used;
        }
        k_spin_unlock(&s.rx_lock_, key);
    }
    if (notify) {
        const CanRxNotification pending{&s.registry_, atomic_get(&s.registry_.callback_generation),
                                        sample};
        if (k_msgq_put(&can_rx_notifications, &pending, K_NO_WAIT) != 0) {
            key = k_spin_lock(&s.rx_lock_);
            ++s.stats_.rx_callback_dropped;
            k_spin_unlock(&s.rx_lock_, key);
        }
    }
}

void CanEndpointStorage::report_state(CanState state, uint8_t tx, uint8_t rx)
{
    // Caller holds rx_lock_.
    if (state != link_) {
        if (state == CanState::bus_off) {
            ++stats_.bus_off;
        } else if (state == CanState::warning) {
            ++stats_.warnings;
        } else if (state == CanState::passive) {
            ++stats_.passive;
        }
        link_ = state;
    }
    stats_.tx_error_counter = tx;
    stats_.rx_error_counter = rx;
}

void CanEndpointStorage::state_changed(void *context, CanState state, uint8_t tx, uint8_t rx)
{
    auto &s = *static_cast<CanEndpointStorage *>(context);
    const auto key = k_spin_lock(&s.rx_lock_);
    ++s.link_version_;
    s.report_state(state, tx, rx);
    k_spin_unlock(&s.rx_lock_, key);
    if (state == CanState::bus_off) {
        s.tx_.link_fault(-ENETUNREACH);
    }
}

CanState CanEndpointStorage::refresh_link()
{
    auto key = k_spin_lock(&rx_lock_);
    const auto version = link_version_;
    k_spin_unlock(&rx_lock_, key);
    uint8_t tx = 0;
    uint8_t rx = 0;
    const auto state = driver_.state(tx, rx);
    key = k_spin_lock(&rx_lock_);
    if (version == link_version_) {
        report_state(state, tx, rx);
    }
    const auto observed = link_;
    k_spin_unlock(&rx_lock_, key);
    return observed;
}

void CanEndpointStorage::clear_rx()
{
    const auto key = k_spin_lock(&rx_lock_);
    for (const auto &entry : registry_) {
        if (entry.route == nullptr) {
            continue;
        }
        auto &route = *entry.route;
        if (route.latest_only_) {
            route.has_latest_ = false;
        } else {
            route.fifo_.clear();
        }
    }
    rx_sequence_ = 0;
    atomic_inc(&registry_.callback_generation);
    k_spin_unlock(&rx_lock_, key);
}

int CanEndpointStorage::fault(int status)
{
    tx_.record_error(status);
    tx_.set_state(EndpointState::faulted);
    wake_service();
    return status;
}

int CanEndpoint::start(CanConfig config)
{
    if (k_current_get() == can_rx_notifier) {
        return -EDEADLK;
    }
    auto &s = storage_;
    ControlLock lock(s.tx_.control, K_MSEC(CONFIG_ROBOT_STOP_TIMEOUT_MS));
    if (!lock) {
        return -ETIMEDOUT;
    }
    if (state() != EndpointState::stopped) {
        return -EALREADY;
    }
    s.tx_.set_state(EndpointState::starting);
    if (config.recovery_attempts == 0 || config.recovery_interval_ms == 0) {
        return s.fault(-EINVAL);
    }
    bool formats[2]{};
    CanFilter filters[2]{};
    for (const auto &entry : s.registry_) {
        const auto filter = entry.filter;
        const auto limit = can_id_limit(filter.extended);
        if (entry.route && entry.route->latest_only_ && filter.mask != limit) {
            return s.fault(-EINVAL);
        }
        const size_t format = filter.extended;
        auto &combined = filters[format];
        if (!formats[format]) {
            combined = filter;
            formats[format] = true;
        } else {
            // One hardware mask per ID format admits every configured route.
            // The endpoint applies each exact route rule in software.
            combined.mask &= filter.mask & ~(combined.id ^ filter.id);
        }
    }
    const CanFilter *first = formats[0] ? filters : filters + 1;
    const size_t count = formats[0] + formats[1];
    s.config_ = config;
    s.attempts_ = 0;
    s.next_attempt_us_ = 0;
    // The static routes on a logical bus have one active endpoint owner.
    if (!atomic_ptr_cas(&s.registry_.owner, nullptr, &s)) {
        return s.fault(-EBUSY);
    }
    const int status = s.driver_.start(first, count, config.loopback,
                                       config.manual_recovery, CanEndpointStorage::receive,
                                       CanEndpointStorage::state_changed, &s);
    if (status != 0) {
        atomic_ptr_set(&s.registry_.owner, nullptr);
        return s.fault(status);
    }
    s.clear_rx();
    s.tx_.open_session();
    const auto link = s.refresh_link();
    if (!usable(link)) {
        s.tx_.link_fault(-ENETUNREACH);
    }
    return 0;
}

int CanEndpoint::stop()
{
    if (k_current_get() == can_rx_notifier) {
        return -EDEADLK;
    }
    auto &s = storage_;
    if (state() == EndpointState::stopped) {
        return 0;
    }
    s.tx_.set_state(EndpointState::quiescing);
    ControlLock lock(s.tx_.control, K_MSEC(CONFIG_ROBOT_STOP_TIMEOUT_MS));
    if (!lock) {
        return s.fault(-ETIMEDOUT);
    }
    s.tx_.cancel_queued(-ECANCELED);
    if (!s.tx_.wait_for_publishers()) {
        return s.fault(-ETIMEDOUT);
    }
    const bool owned = atomic_ptr_get(&s.registry_.owner) == &s;
    if (owned) {
        ControlLock callbacks(s.registry_.callback_lock, K_MSEC(CONFIG_ROBOT_STOP_TIMEOUT_MS));
        if (!callbacks) {
            return s.fault(-ETIMEDOUT);
        }
        const int status = s.driver_.stop();
        if (status != 0) {
            return s.fault(status);
        }
        s.clear_rx();
        const auto key = k_spin_lock(&s.rx_lock_);
        for (const auto &entry : s.registry_) {
            if (entry.direct) {
                *entry.direct = {};
            }
        }
        k_spin_unlock(&s.rx_lock_, key);
        atomic_ptr_set(&s.registry_.owner, nullptr);
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    s.report_state(CanState::stopped, 0, 0);
    k_spin_unlock(&s.rx_lock_, key);
    s.tx_.finish_stopped(TxOutcome::cancelled, -ECANCELED);
    return 0;
}

int CanEndpoint::recover()
{
    if (k_current_get() == can_rx_notifier) {
        return -EDEADLK;
    }
    auto &s = storage_;
    ControlLock lock(s.tx_.control, K_NO_WAIT);
    if (!lock) {
        return -EAGAIN;
    }
    if (state() != EndpointState::recovering) {
        return -EINVAL;
    }
    s.tx_.cancel_queued(-ENETUNREACH);
    const auto now = monotonic_us();
    if (now < s.next_attempt_us_) {
        return -EAGAIN;
    }
    const auto faults = s.tx_.fault_count();
    auto link = s.refresh_link();
    int status = -ENETUNREACH;
    if (link == CanState::bus_off && s.config_.manual_recovery) {
        status = s.driver_.recover(s.config_.recovery_interval_ms);
        link = s.refresh_link();
    }
    if (usable(link) && !s.tx_.in_flight()) {
        ControlLock callbacks(s.registry_.callback_lock, K_NO_WAIT);
        if (!callbacks) {
            return -EAGAIN;
        }
        s.clear_rx();
        if (s.tx_.resume(faults)) {
            s.attempts_ = 0;
            s.next_attempt_us_ = 0;
            return 0;
        }
    }
    if (++s.attempts_ >= s.config_.recovery_attempts) {
        return s.fault(status < 0 ? status : -ETIMEDOUT);
    }
    s.next_attempt_us_ = monotonic_us() + uint64_t(s.config_.recovery_interval_ms) * 1000;
    return -EAGAIN;
}

EndpointState CanEndpoint::state() const
{
    return storage_.tx_.state();
}

LinkSnapshot CanEndpoint::link_snapshot() const { return storage_.tx_.link_snapshot(); }
void CanEndpoint::watch_link(LinkWatch &watch) { storage_.tx_.watch_link(watch); }
void CanEndpoint::unwatch_link(LinkWatch &watch) { storage_.tx_.unwatch_link(watch); }

CanState CanEndpoint::link_state() const
{
    auto &s = storage_;
    const auto key = k_spin_lock(&s.rx_lock_);
    const auto link = s.link_;
    k_spin_unlock(&s.rx_lock_, key);
    return link;
}

Submission CanEndpoint::try_submit(const CanFrame &frame, TxOptions options)
{
    return valid_can_frame(frame) ? storage_.tx_.submit(&frame, sizeof(frame), options)
                                  : storage_.tx_.reject_invalid();
}

bool CanEndpoint::try_take_completion(TxCompletion &completion)
{
    return storage_.tx_.take_completion(completion);
}

TxQueue &CanEndpoint::tx_queue() { return storage_.tx_; }

bool CanEndpoint::try_receive(CanFrame &frame, const CanRxRegistration &registration)
{
    auto &s = storage_;
    if (!s.registry_.contains(registration) || !registration.route || registration.route->latest_only_) {
        return false;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    const bool available = state() == EndpointState::running && registration.route->fifo_.pop(frame) &&
                           frame.session == s.tx_.session();
    k_spin_unlock(&s.rx_lock_, key);
    return available;
}

bool CanEndpoint::read_latest(const CanRxRegistration &registration, CanFrame &frame)
{
    auto &s = storage_;
    if (!s.registry_.contains(registration) || !registration.route || !registration.route->latest_only_) {
        return false;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    const auto &route = *registration.route;
    const bool available = state() == EndpointState::running && route.has_latest_ &&
                           route.latest_.session == s.tx_.session();
    if (available) {
        frame = route.latest_;
    }
    k_spin_unlock(&s.rx_lock_, key);
    return available;
}

int CanEndpoint::watch_latest(const CanRxRegistration &registration, k_sem &notification)
{
    auto &s = storage_;
    if (!s.registry_.contains(registration) || !registration.route || !registration.route->latest_only_) {
        return -EINVAL;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    auto &route = *registration.route;
    int status = 0;
    if (atomic_ptr_get(&s.registry_.owner) != &s || state() != EndpointState::running) {
        status = -ENETDOWN;
    } else if (route.notification_) {
        status = -EBUSY;
    } else {
        route.has_latest_ = false;
        route.notification_ = &notification;
    }
    k_spin_unlock(&s.rx_lock_, key);
    return status;
}

void CanEndpoint::unwatch_latest(const CanRxRegistration &registration, k_sem &notification)
{
    auto &s = storage_;
    if (!s.registry_.contains(registration) || !registration.route) {
        return;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    if (registration.route->notification_ == &notification) {
        registration.route->notification_ = nullptr;
    }
    k_spin_unlock(&s.rx_lock_, key);
}

bool CanEndpoint::owns_rx_registration(const CanRxRegistration &registration) const
{
    return storage_.registry_.contains(registration) &&
           atomic_ptr_get(&storage_.registry_.owner) == &storage_;
}

int CanEndpoint::bind_rx(const CanRxRegistration &registration, CanRxCallback callback,
                         void *context)
{
    auto &s = storage_;
    if (!s.registry_.contains(registration) || !registration.direct || !callback) {
        return -EINVAL;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    int status = 0;
    if (atomic_ptr_get(&s.registry_.owner) != &s || state() != EndpointState::running) {
        status = -ENETDOWN;
    } else if (registration.direct->callback) {
        status = -EBUSY;
    } else {
        *registration.direct = {callback, context};
    }
    k_spin_unlock(&s.rx_lock_, key);
    return status;
}

void CanEndpoint::unbind_rx(const CanRxRegistration &registration, void *context)
{
    auto &s = storage_;
    if (!s.registry_.contains(registration) || !registration.direct) {
        return;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    if (atomic_ptr_get(&s.registry_.owner) == &s && registration.direct->context == context) {
        *registration.direct = {};
    }
    k_spin_unlock(&s.rx_lock_, key);
}

CanStats CanEndpoint::snapshot_stats() const
{
    auto &s = storage_;
    const auto key = k_spin_lock(&s.rx_lock_);
    auto stats = s.stats_;
    k_spin_unlock(&s.rx_lock_, key);
    stats.tx = s.tx_.stats();
    return stats;
}

bool CanEndpoint::snapshot_route_stats(const CanRxRegistration &registration, CanRouteStats &stats) const
{
    auto &s = storage_;
    if (!s.registry_.contains(registration) || !registration.route) {
        return false;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    const bool owned = atomic_ptr_get(&s.registry_.owner) == &s;
    if (owned) {
        stats = registration.route->stats_;
    }
    k_spin_unlock(&s.rx_lock_, key);
    return owned;
}

int CanEndpointStorage::send(void *context, TxQueue::Slot &slot)
{
    auto &s = *static_cast<CanEndpointStorage *>(context);
    const int status = s.driver_.try_send(*static_cast<const CanFrame *>(slot.payload),
                                           [](const device *, int status, void *arg) {
        auto &request = *static_cast<TxQueue::Slot *>(arg);
        const bool link_down = status == -ENETUNREACH || status == -ENETDOWN;
        auto outcome = status == 0 ? TxOutcome::sent : TxOutcome::failed;
        if (link_down && request.owner->state() == EndpointState::quiescing) {
            outcome = TxOutcome::cancelled;
        } else if (link_down) {
            request.owner->link_fault(status);
        }
        TxQueue::complete(request, outcome, status);
    }, &slot);
    if (status == -ENETUNREACH || status == -ENETDOWN) {
        s.tx_.link_fault(status);
    }
    return status;
}

ServiceWork CanEndpoint::service()
{
    auto &s = storage_;
    ControlLock lock(s.tx_.control, K_NO_WAIT);
    if (!lock) {
        return ServiceWork::retry;
    }
    const auto observed = state();
    if (observed == EndpointState::recovering || observed == EndpointState::faulted) {
        s.tx_.cancel_queued(-ENETUNREACH);
        return ServiceWork::idle;
    }
    return s.tx_.service(&s, CanEndpointStorage::send);
}

} // namespace robot::communication
