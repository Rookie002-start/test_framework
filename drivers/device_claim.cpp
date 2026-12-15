#include "drivers/device_claim.hpp"

#include <zephyr/kernel.h>

namespace robot::drivers {
namespace {

k_spinlock claim_lock;

} // namespace

DeviceClaim *DeviceClaim::claims_;

bool DeviceClaim::acquire(const device *dev)
{
    const auto key = k_spin_lock(&claim_lock);
    for (auto *claim = claims_; claim != nullptr; claim = claim->next_) {
        if (claim->device_ == dev) {
            k_spin_unlock(&claim_lock, key);
            return false;
        }
    }
    device_ = dev;
    next_ = claims_;
    claims_ = this;
    k_spin_unlock(&claim_lock, key);
    return true;
}

void DeviceClaim::release()
{
    const auto key = k_spin_lock(&claim_lock);
    auto **link = &claims_;
    while (*link != nullptr && *link != this) {
        link = &(*link)->next_;
    }
    if (*link == this) {
        *link = next_;
    }
    device_ = nullptr;
    next_ = nullptr;
    k_spin_unlock(&claim_lock, key);
}

} // namespace robot::drivers
