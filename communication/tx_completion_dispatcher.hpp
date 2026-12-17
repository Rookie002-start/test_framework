#pragma once

#include "communication/submit_result.hpp"

#include <zephyr/kernel.h>

namespace robot::communication {

class TxQueue;

// Static storage (or lifetime through all outstanding submissions). Detach
// waits for callback return and invalidates all bindings from this activation.
class TxCompletionReceiver {
public:
    using Handler = void (*)(void *, const TxCompletion &);

    TxCompletionReceiver(Handler handler, void *context) : handler_(handler), context_(context)
    {
        k_mutex_init(&gate_);
    }
    TxCompletionReceiver(const TxCompletionReceiver &) = delete;
    TxCompletionReceiver &operator=(const TxCompletionReceiver &) = delete;

    void attach();
    void detach();

private:
    friend class TxQueue;
    friend class TxCompletionDispatcher;

    Handler handler_;
    void *context_;
    k_mutex gate_{};
    atomic_t epoch_{};
};

struct TxCompletionBinding {
    TxCompletionReceiver *receiver{};
    atomic_val_t epoch{};
};

// Invoked only by the managed service. The budget preserves endpoint fairness.
class TxCompletionDispatcher {
public:
    static bool drain(TxQueue &queue, const char *endpoint, unsigned budget);
};

} // namespace robot::communication
