#pragma once

namespace robot::communication {
class CanEndpoint;
class UartEndpoint;
}

namespace robot::runtime {
class DeviceRuntime;
}

namespace robot::device {

// App supplies the shared endpoints it has started. Devices retain only the
// dependencies they use; the context itself need only live through init().
struct DeviceContext {
    communication::CanEndpoint *can{};
    communication::UartEndpoint *uart{};
    const runtime::DeviceRuntime *runtime{};
};

enum class DeviceState { uninitialized, initialized, started, stopped, error };

// Static instances owned by their device modules. Serialize lifecycle calls
// on one control thread. Business and lifecycle APIs have independent duties.
class IDevice {
public:
    // On failure init() and start() leave the device quiescent and in error.
    // init() can be retried from error; start() accepts initialized or stopped.
    virtual int init(const DeviceContext &context) = 0;
    virtual int start() = 0;
    // A failed stop must leave the state started if work still needs stopping.
    virtual int stop() = 0;
    virtual DeviceState state() const = 0;

protected:
    ~IDevice() = default;
};

} // namespace robot::device
