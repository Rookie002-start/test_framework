#include "device/motor/dji/m3508/m3508.hpp"

#include "communication/can/setup.hpp"
#include "device/manager/device_registry.hpp"
#include "device/motor/dji/c620_current_group.hpp"
#include "device/motor/dji/protocol/c620.hpp"
#include "runtime/device_runtime.hpp"

#include <errno.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

static_assert(DT_PROP(DT_CHOSEN(zephyr_canbus), bitrate) == 1000000,
              "C620 requires a 1 Mbit/s CAN bus");

namespace robot::device::motor::dji {
namespace {

using communication::EndpointState;
using communication::LinkSnapshot;

LOG_MODULE_REGISTER(robot_m3508);
K_THREAD_STACK_DEFINE(m3508_stack, 768);

CAN_RX_REGISTER(can1, m3508_feedback, feedback_id(CONFIG_ROBOT_M3508_ID), 0x7ff, false);

class M3508Device final : public IDevice {
public:
    int init(const DeviceContext &context) override
    {
        // CAN installs the static route at endpoint startup. Check that the
        // supplied endpoint owns that route before binding the device to it.
        communication::CanRouteStats stats{};
        if (!context.runtime || !context.can || context.can->state() != EndpointState::running ||
            !context.can->snapshot_route_stats(m3508_feedback, stats)) {
            state_ = DeviceState::error;
            return -ENODEV;
        }
        endpoint_ = context.can;
        runtime_ = context.runtime;
        state_ = DeviceState::initialized;
        return 0;
    }

    int start() override
    {
        const int status = endpoint_->watch_latest(m3508_feedback, task_.notification());
        if (status != 0) {
            state_ = DeviceState::error;
            return status;
        }
        completion_.attach();
        group.connect(*endpoint_, &completion_);
        endpoint_->watch_link(link_watch_);
        runtime_->start(task_, m3508_stack, K_THREAD_STACK_SIZEOF(m3508_stack),
                        [](void *self, bool notified) {
                            static_cast<M3508Device *>(self)->run(notified);
                        }, this, K_MSEC(25));
        state_ = DeviceState::started;
        return 0;
    }

    int stop() override
    {
        group.disconnect();
        completion_.detach();
        endpoint_->unwatch_latest(m3508_feedback, task_.notification());
        endpoint_->unwatch_link(link_watch_);
        task_.stop();
        motor.set_link(false);
        availability_ = Availability::link_down;
        state_ = DeviceState::stopped;
        return 0;
    }

    DeviceState state() const override { return state_; }

    M3508 motor{{CONFIG_ROBOT_M3508_ID}};
    C620CurrentGroup group{CONFIG_ROBOT_M3508_ID <= 4 ? C620Group::ids_1_to_4 : C620Group::ids_5_to_8};

private:
    void update_link(LinkSnapshot link)
    {
        if (link.state != link_.state || link.session != link_.session || link.faults != link_.faults) {
            group.link_changed();
        }
        if (link.session != link_.session || link.faults != link_.faults) {
            motor.set_link(false);
        }
        motor.set_link(link.state == EndpointState::running);
        link_ = link;
    }

    void run(bool notified)
    {
        if (notified) {
            CanFrame frame{};
            const bool received = endpoint_->read_latest(m3508_feedback, frame);
            update_link(endpoint_->link_snapshot());
            if (received && link_.state == EndpointState::running && frame.session == link_.session) {
                motor.receive(frame);
            }
        }
        const auto state = motor.latest(communication::monotonic_us()).state;
        if (availability_ != state) {
            availability_ = state;
            LOG_INF("M3508 %u state: %d", CONFIG_ROBOT_M3508_ID, static_cast<int>(state));
        }
    }

    communication::CanEndpoint *endpoint_{};
    const runtime::DeviceRuntime *runtime_{};
    runtime::DeviceTask task_;
    communication::LinkWatch link_watch_{task_.notification()};
    communication::TxCompletionReceiver completion_{
        [](void *self, const communication::TxCompletion &completion) {
            static_cast<M3508Device *>(self)->group.accept_completion(completion);
        }, this};
    LinkSnapshot link_{};
    Availability availability_{Availability::link_down};
    DeviceState state_{DeviceState::uninitialized};
};

M3508Device registered_motor;
ROBOT_DEVICE_REGISTER(m3508, registered_motor);

} // namespace

M3508 &registered_m3508() { return registered_motor.motor; }
C620CurrentGroup &registered_c620_group() { return registered_motor.group; }

} // namespace robot::device::motor::dji
