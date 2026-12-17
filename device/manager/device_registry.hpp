#pragma once

#include "device/manager/device.hpp"

#include <zephyr/sys/iterable_sections.h>

namespace robot::device {

struct DeviceDescriptor {
    const char *name;
    IDevice *instance;
};

extern "C" {
TYPE_SECTION_START_EXTERN(const DeviceDescriptor, robot_device);
TYPE_SECTION_END_EXTERN(const DeviceDescriptor, robot_device);
}

} // namespace robot::device

// Use a unique identifier and a static instance at namespace scope in an app .cpp.
#define ROBOT_DEVICE_REGISTER(name, instance)                                                   \
    static constinit const TYPE_SECTION_ITERABLE(::robot::device::DeviceDescriptor,              \
                                                name##_device, robot_device, name) = {           \
        #name, &(instance)}
