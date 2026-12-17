#pragma once

struct device;

namespace robot::drivers {

// A stopped adapter releases its device only after its callbacks have retired.
class DeviceClaim {
public:
    bool acquire(const ::device *dev);
    void release();

private:
    static DeviceClaim *claims_;
    const ::device *device_{};
    DeviceClaim *next_{};
};

} // namespace robot::drivers
