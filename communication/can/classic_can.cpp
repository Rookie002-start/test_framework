#include "communication/can/setup.hpp"

namespace robot::communication {
namespace {

bool usable(CanState state)
{
    return state == CanState::active || state == CanState::warning || state == CanState::passive;
}

} // namespace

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
    k_spin_unlock(&s.rx_lock_, key);

    CanFrame sample = *frame;
    sample.session = session;
    sample.sequence = sequence;
    for (size_t index = 0; index < s.route_count_; ++index) {
        auto &route = s.routes_[index];
        const auto filter = route.filter_;
        if (sample.extended != filter.extended || ((sample.id ^ filter.id) & filter.mask) != 0) {
            continue;
        }
        if (route.latest_only_) {
            key = k_spin_lock(&s.rx_lock_);
            if (route.has_latest_) {
                ++route.stats_.overwritten;
                ++s.stats_.latest_overwritten;
            }
            route.latest_ = sample;
            route.has_latest_ = true;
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
    for (size_t i = 0; i < route_count_; ++i) {
        auto &route = routes_[i];
        if (route.latest_only_) {
            const auto key = k_spin_lock(&rx_lock_);
            route.has_latest_ = false;
            k_spin_unlock(&rx_lock_, key);
        } else {
            route.fifo_.clear();
        }
    }
    const auto key = k_spin_lock(&rx_lock_);
    rx_sequence_ = 0;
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
    for (size_t i = 0; i < s.route_count_; ++i) {
        const auto &route = s.routes_[i];
        const auto filter = route.filter_;
        const auto limit = can_id_limit(filter.extended);
        if ((filter.id | filter.mask) > limit || (route.latest_only_ && filter.mask != limit)) {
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
    s.clear_rx();
    const int status = s.driver_.start(first, count, config.loopback,
                                       config.manual_recovery, CanEndpointStorage::receive,
                                       CanEndpointStorage::state_changed, &s);
    if (status != 0) {
        return s.fault(status);
    }
    s.tx_.open_session();
    const auto link = s.refresh_link();
    if (!usable(link)) {
        s.tx_.link_fault(-ENETUNREACH);
    }
    return 0;
}

int CanEndpoint::stop()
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
    s.tx_.cancel_queued(-ECANCELED);
    if (!s.tx_.wait_for_publishers()) {
        return s.fault(-ETIMEDOUT);
    }
    const int status = s.driver_.stop();
    if (status != 0) {
        return s.fault(status);
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    s.report_state(CanState::stopped, 0, 0);
    k_spin_unlock(&s.rx_lock_, key);
    s.clear_rx();
    s.tx_.finish_stopped(TxOutcome::cancelled, -ECANCELED);
    return 0;
}

int CanEndpoint::recover()
{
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

bool CanEndpoint::try_receive(CanFrame &frame, size_t route)
{
    auto &s = storage_;
    return state() == EndpointState::running && route < s.route_count_ &&
           !s.routes_[route].latest_only_ && s.routes_[route].fifo_.pop(frame) &&
           frame.session == s.tx_.session();
}

bool CanEndpoint::read_latest(size_t route, CanFrame &frame)
{
    auto &s = storage_;
    if (state() != EndpointState::running || route >= s.route_count_) {
        return false;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    const bool available = s.routes_[route].has_latest_;
    if (available) {
        frame = s.routes_[route].latest_;
    }
    k_spin_unlock(&s.rx_lock_, key);
    return available && frame.session == s.tx_.session();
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

bool CanEndpoint::snapshot_route_stats(size_t route, CanRouteStats &stats) const
{
    auto &s = storage_;
    if (route >= s.route_count_) {
        return false;
    }
    const auto key = k_spin_lock(&s.rx_lock_);
    stats = s.routes_[route].stats_;
    k_spin_unlock(&s.rx_lock_, key);
    return true;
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
