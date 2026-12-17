#pragma once

#include "device/manager/device.hpp"

namespace robot::device {

struct DeviceResult {
    int status{};
    const char *name{};
};

// A single lifecycle owner drives the static registry in linker section order.
// Stop and rollback run in reverse order.
class DeviceManager {
public:
    // Skip devices that have already initialized successfully, even after stop.
    DeviceResult init_all(const DeviceContext &context);
    DeviceResult start_all();
    DeviceResult stop_all();
    IDevice *find(const char *name) const;
};

} // namespace robot::device
