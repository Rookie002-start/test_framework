#pragma once

#include <stdint.h>

#ifdef __ZEPHYR__
#include <zephyr/spinlock.h>
#else
#include <mutex>
#endif

namespace robot::device {

class StateLock {
public:
    class Guard {
    public:
#ifdef __ZEPHYR__
        explicit Guard(StateLock &lock) : lock_(lock), key_(k_spin_lock(&lock_.lock_)) {}
        ~Guard() { k_spin_unlock(&lock_.lock_, key_); }
#else
        explicit Guard(StateLock &lock) : guard_(lock.lock_) {}
#endif
        Guard(const Guard &) = delete;
        Guard &operator=(const Guard &) = delete;

    private:
#ifdef __ZEPHYR__
        StateLock &lock_;
        k_spinlock_key_t key_;
#else
        std::lock_guard<std::mutex> guard_;
#endif
    };

private:
#ifdef __ZEPHYR__
    k_spinlock lock_{};
#else
    std::mutex lock_;
#endif
};

enum class Availability { waiting_feedback, online, timed_out, link_down };

inline Availability availability(bool link_up, bool seen, uint64_t received_at_us,
                                 uint64_t now_us, uint64_t timeout_us)
{
    if (!link_up) {
        return Availability::link_down;
    }
    if (!seen) {
        return Availability::waiting_feedback;
    }
    return now_us >= received_at_us && now_us - received_at_us >= timeout_us
               ? Availability::timed_out : Availability::online;
}

} // namespace robot::device
