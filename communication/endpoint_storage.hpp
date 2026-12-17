#pragma once

#include "communication/link.hpp"
#include "communication/tx_completion_dispatcher.hpp"

#include <errno.h>
#include <stddef.h>
#include <zephyr/kernel.h>

namespace robot::communication {

enum class ServiceWork { idle, ready, retry };
void wake_service();

class ControlLock {
public:
    ControlLock(k_mutex &mutex, k_timeout_t timeout) : mutex_(mutex)
    {
        locked_ = k_mutex_lock(&mutex_, timeout) == 0;
    }
    ~ControlLock()
    {
        if (locked_) {
            k_mutex_unlock(&mutex_);
        }
    }
    ControlLock(const ControlLock &) = delete;
    explicit operator bool() const { return locked_; }

private:
    k_mutex &mutex_;
    bool locked_;
};

class TxQueue {
public:
    struct Slot {
        TxQueue *owner;
        void *payload;
        Slot *next;
        TxPriority priority;
        uint64_t expires_at_us;
        TxCompletionBinding binding;
        TxCompletion completion;
    };
    using Send = int (*)(void *, Slot &);

    TxQueue() = default;
    TxQueue(const TxQueue &) = delete;
    TxQueue &operator=(const TxQueue &) = delete;

    Submission submit(const void *prefix, size_t prefix_size, TxOptions options,
                      const void *body = nullptr, size_t body_size = 0);
    Submission reject_invalid();
    bool take_completion(TxCompletion &completion, TxCompletionBinding *binding = nullptr);
    void manage_completions(bool managed);
    TxStats stats();
    EndpointState state();
    uint32_t session();
    LinkSnapshot link_snapshot();
    void watch_link(LinkWatch &watch);
    void unwatch_link(LinkWatch &watch);
    void set_state(EndpointState state);
    void open_session();
    void link_fault(int status);
    uint32_t fault_count();
    bool resume(uint32_t fault_count);
    void record_error(int status);
    void record_recovery();
    bool wait_for_publishers();
    void cancel_queued(int status);
    void settle_faulted();
    void finish_stopped(TxOutcome outcome, int status);
    bool in_flight();

    // The service and lifecycle owner serialize these calls with control.
    k_mutex control{};
    ServiceWork service(void *endpoint, Send send);
    static void complete(Slot &slot, TxOutcome outcome, int status);

protected:
    void init(Slot *slots, void *payloads, size_t stride, size_t normal, size_t high);

private:
    struct List {
        Slot *head{};
        Slot *tail{};
        uint32_t size{};
        void push(Slot &slot);
        Slot *pop();
    };

    static size_t priority_index(TxPriority priority) { return priority == TxPriority::high; }
    void finish(Slot &slot, TxOutcome outcome, int status, uint64_t now);
    void error(int status, uint64_t now);
    void notify_link();

    k_spinlock lock_{};
    k_sem publishers_finished_{};
    List free_[2]{};
    List queued_[2]{};
    List completed_{};
    Slot *active_{};
    Slot *retry_{};
    bool dispatching_{};
    bool callback_completed_{};
    bool managed_completions_{};
    uint8_t high_streak_{};
    uint32_t publishers_{};
    uint32_t session_{};
    uint32_t faults_{};
    uint64_t next_sequence_{};
    EndpointState state_{EndpointState::stopped};
    TxStats stats_{};
    LinkWatch *watches_{};
};

template<typename Payload, size_t Normal = CONFIG_ROBOT_TX_NORMAL_DEPTH,
         size_t High = CONFIG_ROBOT_TX_HIGH_DEPTH>
class TxStorage final : public TxQueue {
public:
    static_assert(Normal > 0 && High > 0);
    TxStorage() { init(slots_, &payloads_, sizeof(Payload), Normal, High); }

private:
    Slot slots_[Normal + High]{};
    Payload payloads_[Normal + High]{};
};

// Message queue storage is supplied by the application and outlives the endpoint.
template<typename Item>
class RxQueue {
public:
    RxQueue() = default;
    template<size_t Depth>
    explicit RxQueue(Item (&buffer)[Depth])
    {
        k_msgq_init(&queue_, reinterpret_cast<char *>(buffer), sizeof(Item), Depth);
    }
    RxQueue(const RxQueue &) = delete;
    RxQueue &operator=(const RxQueue &) = delete;

    bool push(const Item &item) { return k_msgq_put(&queue_, &item, K_NO_WAIT) == 0; }
    bool pop(Item &item) { return k_msgq_get(&queue_, &item, K_NO_WAIT) == 0; }
    void clear() { k_msgq_purge(&queue_); }
    uint32_t used() { return k_msgq_num_used_get(&queue_); }

private:
    k_msgq queue_{};
};

} // namespace robot::communication
