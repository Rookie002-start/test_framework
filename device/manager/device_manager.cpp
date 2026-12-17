#include "device/manager/device_manager.hpp"

#include "device/manager/device_registry.hpp"

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>

namespace robot::device {
namespace {

LOG_MODULE_REGISTER(robot_device_manager);

const auto *begin() { return TYPE_SECTION_START(robot_device); }
const auto *end() { return TYPE_SECTION_END(robot_device); }

} // namespace

DeviceResult DeviceManager::init_all(const DeviceContext &context)
{
    for (auto *entry = begin(); entry != end(); ++entry) {
        for (auto *previous = begin(); previous != entry; ++previous) {
            if (entry->instance == previous->instance || strcmp(entry->name, previous->name) == 0) {
                return {-EEXIST, entry->name};
            }
        }
    }

    for (auto *entry = begin(); entry != end(); ++entry) {
        const auto state = entry->instance->state();
        if (state != DeviceState::uninitialized && state != DeviceState::error) {
            continue;
        }
        const int status = entry->instance->init(context);
        if (status != 0) {
            stop_all();
            return {status, entry->name};
        }
    }
    return {};
}

DeviceResult DeviceManager::start_all()
{
    const DeviceDescriptor *running = nullptr;
    bool ready = false;
    for (auto *entry = begin(); entry != end(); ++entry) {
        const auto state = entry->instance->state();
        if (state == DeviceState::started) {
            running = entry;
        } else if (state == DeviceState::initialized || state == DeviceState::stopped) {
            ready = true;
        } else {
            return {-EPERM, entry->name};
        }
    }
    if (running) {
        // After a failed stop, finish stopping before starting a new batch.
        // Otherwise section order would no longer match actual start order.
        return ready ? DeviceResult{-EBUSY, running->name} : DeviceResult{};
    }

    for (auto *entry = begin(); entry != end(); ++entry) {
        const int status = entry->instance->start();
        if (status != 0) {
            stop_all();
            return {status, entry->name};
        }
    }
    return {};
}

DeviceResult DeviceManager::stop_all()
{
    DeviceResult result{};
    for (auto *entry = end(); entry != begin();) {
        --entry;
        if (entry->instance->state() != DeviceState::started) {
            continue;
        }
        const int status = entry->instance->stop();
        if (status != 0) {
            LOG_ERR("Device %s stop failed: %d", entry->name, status);
            if (result.status == 0) {
                result = {status, entry->name};
            }
        }
    }
    return result;
}

IDevice *DeviceManager::find(const char *name) const
{
    if (name != nullptr) {
        for (auto *entry = begin(); entry != end(); ++entry) {
            if (strcmp(entry->name, name) == 0) {
                return entry->instance;
            }
        }
    }
    return nullptr;
}

} // namespace robot::device
