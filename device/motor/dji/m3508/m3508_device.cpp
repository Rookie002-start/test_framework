#include "device/motor/dji/m3508/m3508.hpp"

#include "communication/can/setup.hpp"
#include "device/manager/device_registry.hpp"
#include "device/motor/dji/protocol/c620.hpp"

#include <errno.h>
#include <zephyr/devicetree.h>

static_assert(DT_PROP(DT_CHOSEN(zephyr_canbus), bitrate) == 1000000,
              "C620 requires a 1 Mbit/s CAN bus");

namespace robot::device::motor::dji {
namespace {

using communication::EndpointState;

CAN_RX_REGISTER(can1, m3508_feedback, feedback_id(CONFIG_ROBOT_M3508_ID), 0x7ff, false);

class M3508Device final : public IDevice {
public:
    int init(const DeviceContext &context) override
    {
        // CAN installs the static route at endpoint startup. Check that the
        // supplied endpoint owns that route before binding the device to it.
        communication::CanRouteStats stats{};
        if (!context.can || context.can->state() != EndpointState::running ||
            !context.can->snapshot_route_stats(m3508_feedback, stats)) {
            state_ = DeviceState::error;
            return -ENODEV;
        }
        endpoint_ = context.can;
        state_ = DeviceState::initialized;
        return 0;
    }

    int start() override
    {
        if (endpoint_->state() != EndpointState::running) {
            state_ = DeviceState::error;
            return -ENETDOWN;
        }
        motor.set_link(true);
        state_ = DeviceState::started;
        return 0;
    }

    int stop() override
    {
        motor.set_link(false);
        state_ = DeviceState::stopped;
        return 0;
    }

    DeviceState state() const override { return state_; }

    void poll()
    {
        if (state_ != DeviceState::started) {
            return;
        }
        const bool online = endpoint_->state() == EndpointState::running;
        motor.set_link(online);
        CanFrame frame{};
        if (online && endpoint_->read_latest(m3508_feedback, frame)) {
            motor.receive(frame);
        }
    }

    M3508 motor{{CONFIG_ROBOT_M3508_ID}};

private:
    communication::CanEndpoint *endpoint_{};
    DeviceState state_{DeviceState::uninitialized};
};

M3508Device registered_motor;
ROBOT_DEVICE_REGISTER(m3508, registered_motor);

} // namespace

M3508 &registered_m3508() { return registered_motor.motor; }
void poll_m3508() { registered_motor.poll(); }

} // namespace robot::device::motor::dji
