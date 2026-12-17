#include "communication/tx_completion_dispatcher.hpp"

#include "communication/endpoint_storage.hpp"

#include <zephyr/logging/log.h>

namespace robot::communication {

LOG_MODULE_REGISTER(robot_tx_completion);

void TxCompletionReceiver::attach()
{
    ControlLock lock(gate_, K_FOREVER);
    if ((atomic_get(&epoch_) & 1) == 0) {
        atomic_inc(&epoch_);
    }
}

void TxCompletionReceiver::detach()
{
    ControlLock lock(gate_, K_FOREVER);
    if ((atomic_get(&epoch_) & 1) != 0) {
        atomic_inc(&epoch_);
    }
}

bool TxCompletionDispatcher::drain(TxQueue &queue, const char *endpoint, unsigned budget)
{
    for (unsigned count = 0; count < budget; ++count) {
        TxCompletion completion{};
        TxCompletionBinding binding{};
        if (!queue.take_completion(completion, &binding)) {
            return false;
        }
        if (auto *receiver = binding.receiver) {
            ControlLock lock(receiver->gate_, K_FOREVER);
            if (atomic_get(&receiver->epoch_) == binding.epoch) {
                receiver->handler_(receiver->context_, completion);
            }
        }
        if (completion.outcome == TxOutcome::failed || completion.outcome == TxOutcome::unknown) {
            LOG_WRN("%s TX outcome %d, backend status %d", endpoint,
                    static_cast<int>(completion.outcome), completion.backend_status);
        }
    }
    return true;
}

} // namespace robot::communication
