#include "device/referee/referee.hpp"

#include "device/manager/device_registry.hpp"
#include "runtime/device_runtime.hpp"

#include <errno.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

static_assert(DT_PROP(DT_ALIAS(robot_uart), current_speed) == 115200,
              "The referee regular link requires a 115200 baud UART");

namespace robot::device::referee {
namespace {

using communication::EndpointState;
using communication::LinkSnapshot;

LOG_MODULE_REGISTER(robot_referee);
K_THREAD_STACK_DEFINE(referee_stack, 1024);

class RefereeDevice final : public IDevice {
public:
    int init(const DeviceContext &context) override
    {
        // The UART endpoint exposes one FIFO with a single consumer.
        if (!context.runtime || !context.uart || context.uart->state() != EndpointState::running) {
            state_ = DeviceState::error;
            return -ENODEV;
        }
        endpoint_ = context.uart;
        runtime_ = context.runtime;
        state_ = DeviceState::initialized;
        return 0;
    }

    int start() override
    {
        const int status = endpoint_->claim_rx(task_.notification());
        if (status != 0) {
            state_ = DeviceState::error;
            return status;
        }
        endpoint_->watch_link(link_watch_);
        runtime_->start(task_, referee_stack, K_THREAD_STACK_SIZEOF(referee_stack),
                        [](void *self, bool notified) {
                            static_cast<RefereeDevice *>(self)->run(notified);
                        }, this, K_MSEC(250));
        state_ = DeviceState::started;
        return 0;
    }

    int stop() override
    {
        endpoint_->release_rx(task_.notification());
        endpoint_->unwatch_link(link_watch_);
        task_.stop();
        referee.reset();
        availability_ = Availability::link_down;
        state_ = DeviceState::stopped;
        return 0;
    }

    DeviceState state() const override { return state_; }

    Referee referee;

private:
    void update_link(LinkSnapshot link)
    {
        if (link.session != link_.session || link.faults != link_.faults) {
            referee.set_link(false);
        }
        referee.set_link(link.state == EndpointState::running);
        link_ = link;
    }

    void receive()
    {
        update_link(endpoint_->link_snapshot());
        communication::UartChunk chunk{};
        constexpr unsigned budget = 8;
        for (unsigned i = 0; i < budget; ++i) {
            if (!endpoint_->try_receive(chunk, &task_.notification())) {
                return;
            }
            if (link_.state != EndpointState::running || chunk.session != link_.session) {
                update_link(endpoint_->link_snapshot());
            }
            if (link_.state == EndpointState::running && chunk.session == link_.session) {
                referee.receive(chunk);
            }
        }
        task_.notify();
    }

    void run(bool notified)
    {
        if (notified) {
            receive();
        }
        const auto state = referee.latest(communication::monotonic_us()).state;
        if (availability_ != state) {
            availability_ = state;
            LOG_INF("Referee state: %d", static_cast<int>(state));
        }
    }

    communication::UartEndpoint *endpoint_{};
    const runtime::DeviceRuntime *runtime_{};
    runtime::DeviceTask task_;
    communication::LinkWatch link_watch_{task_.notification()};
    LinkSnapshot link_{};
    Availability availability_{Availability::link_down};
    DeviceState state_{DeviceState::uninitialized};
};

RefereeDevice registered_link;
ROBOT_DEVICE_REGISTER(referee, registered_link);

} // namespace

Referee &registered_referee() { return registered_link.referee; }

} // namespace robot::device::referee
