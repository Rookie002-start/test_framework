#include "device/referee/referee.hpp"

#include "device/manager/device_registry.hpp"

#include <errno.h>
#include <zephyr/devicetree.h>

static_assert(DT_PROP(DT_ALIAS(robot_uart), current_speed) == 115200,
              "The referee regular link requires a 115200 baud UART");

namespace robot::device::referee {
namespace {

using communication::EndpointState;

class RefereeDevice final : public IDevice {
public:
    int init(const DeviceContext &context) override
    {
        // The UART endpoint exposes one FIFO with a single consumer.
        if (!context.uart || context.uart->state() != EndpointState::running) {
            state_ = DeviceState::error;
            return -ENODEV;
        }
        endpoint_ = context.uart;
        state_ = DeviceState::initialized;
        return 0;
    }

    int start() override
    {
        if (endpoint_->state() != EndpointState::running) {
            state_ = DeviceState::error;
            return -ENETDOWN;
        }
        referee.set_link(true);
        state_ = DeviceState::started;
        return 0;
    }

    int stop() override
    {
        referee.set_link(false);
        state_ = DeviceState::stopped;
        return 0;
    }

    DeviceState state() const override { return state_; }

    void poll()
    {
        if (state_ != DeviceState::started) {
            return;
        }
        referee.set_link(endpoint_->state() == EndpointState::running);
        communication::UartChunk chunk{};
        for (size_t i = 0; i < CONFIG_ROBOT_UART_RX_QUEUE_DEPTH && endpoint_->try_receive(chunk); ++i) {
            referee.receive(chunk);
        }
    }

    Referee referee;

private:
    communication::UartEndpoint *endpoint_{};
    DeviceState state_{DeviceState::uninitialized};
};

RefereeDevice registered_link;
ROBOT_DEVICE_REGISTER(referee, registered_link);

} // namespace

Referee &registered_referee() { return registered_link.referee; }
void poll_referee() { registered_link.poll(); }

} // namespace robot::device::referee
