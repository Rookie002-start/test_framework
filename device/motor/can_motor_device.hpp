#pragma once

#include "communication/can/setup.hpp"
#include "device/manager/device.hpp"

#include <errno.h>

namespace robot::device::motor {

template<typename Motor>
class CanMotorDevice : public IDevice {
public:
    template<typename Config>
    CanMotorDevice(Config config, const communication::CanRxRegistration &route)
        : motor(config), route_(route) { motor.set_link(false); }

    int init(const DeviceContext &context) override
    {
        if (!context.can || context.can->state() != communication::EndpointState::running ||
            !context.can->owns_rx_registration(route_)) {
            state_ = DeviceState::error;
            return -ENODEV;
        }
        endpoint_ = context.can;
        state_ = DeviceState::initialized;
        return 0;
    }

    int start() override
    {
        motor.set_link(true);
        const int status = endpoint_->bind_rx(route_, [](const CanFrame &frame, void *context) {
            static_cast<Motor *>(context)->receive(frame);
        }, &motor);
        if (status != 0) {
            motor.set_link(false);
            state_ = DeviceState::error;
            return status;
        }
        state_ = DeviceState::started;
        return 0;
    }

    int stop() override
    {
        endpoint_->unbind_rx(route_, &motor);
        motor.set_link(false);
        state_ = DeviceState::stopped;
        return 0;
    }

    DeviceState state() const override { return state_; }
    Motor motor;

protected:
    communication::CanEndpoint *endpoint_{};
    DeviceState state_{DeviceState::uninitialized};

private:
    const communication::CanRxRegistration &route_;
};

} // namespace robot::device::motor
