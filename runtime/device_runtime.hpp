#pragma once

#include <zephyr/kernel.h>

namespace robot::runtime {

// One dedicated worker with coalescing notifications and an optional timeout.
// The owner attaches producers before start and detaches them before stop.
class DeviceTask {
public:
    using Run = void (*)(void *, bool notified);

    DeviceTask() { k_sem_init(&ready_, 0, 1); }
    DeviceTask(const DeviceTask &) = delete;
    DeviceTask &operator=(const DeviceTask &) = delete;

    k_sem &notification() { return ready_; }
    void notify() { k_sem_give(&ready_); }

    void stop()
    {
        atomic_set(&stopping_, 1);
        notify();
        k_thread_join(&thread_, K_FOREVER);
        k_sem_reset(&ready_);
    }

private:
    friend class DeviceRuntime;

    static void run(void *arg, void *, void *)
    {
        auto &task = *static_cast<DeviceTask *>(arg);
        for (;;) {
            const bool notified = k_sem_take(&task.ready_, task.timeout_) == 0;
            if (atomic_get(&task.stopping_)) {
                return;
            }
            task.run_(task.context_, notified);
            k_yield();
        }
    }

    k_thread thread_{};
    k_sem ready_{};
    atomic_t stopping_{};
    k_timeout_t timeout_{K_FOREVER};
    Run run_{};
    void *context_{};
};

class DeviceRuntime {
public:
    explicit constexpr DeviceRuntime(int priority) : priority_(priority) {}

    void start(DeviceTask &task, k_thread_stack_t *stack, size_t stack_size,
               DeviceTask::Run run, void *context, k_timeout_t timeout = K_FOREVER) const
    {
        task.timeout_ = timeout;
        task.run_ = run;
        task.context_ = context;
        atomic_set(&task.stopping_, 0);
        k_thread_create(&task.thread_, stack, stack_size, DeviceTask::run, &task, nullptr,
                        nullptr, priority_, 0, K_NO_WAIT);
    }

private:
    int priority_;
};

} // namespace robot::runtime
