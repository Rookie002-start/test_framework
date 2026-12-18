#include "device/motor/dm/dm_device.hpp"

#include "device/manager/device_registry.hpp"
#include "device/motor/can_motor_device.hpp"

#include <zephyr/devicetree.h>

static_assert(DT_PROP(DT_CHOSEN(zephyr_canbus), bitrate) == 1000000,
              "DM MIT requires a 1 Mbit/s CAN bus");

namespace robot::device::motor::dm {
namespace {

constexpr MitLimits limits =
#if defined(CONFIG_ROBOT_DM_4340)
    dm4340_limits;
#elif defined(CONFIG_ROBOT_DM_4310_48V)
    dm4310_48v_limits;
#else
    dm4310_limits;
#endif

CAN_RX_REGISTER_DIRECT(can1, dm_feedback, CONFIG_ROBOT_DM_MASTER_ID, 0x7ff, false);

class DMDevice final : public CanMotorDevice<DM> {
public:
    DMDevice() : CanMotorDevice(DMConfig{CONFIG_ROBOT_DM_ID, CONFIG_ROBOT_DM_MASTER_ID, limits},
                               dm_feedback) { k_mutex_init(&tx_lock_); }

    int start() override
    {
        communication::ControlLock guard(tx_lock_, K_FOREVER);
        return CanMotorDevice::start();
    }

    int stop() override
    {
        communication::ControlLock guard(tx_lock_, K_FOREVER);
        return CanMotorDevice::stop();
    }

    template<typename Command>
    communication::Submission submit(Command command, uint64_t expires_at_us)
    {
        using communication::SubmitResult;
        CanFrame frame{};
        if (expires_at_us == 0 || motor.encode(command, frame) != protocol::Status::ok) {
            return {SubmitResult::invalid};
        }
        communication::ControlLock guard(tx_lock_, K_FOREVER);
        if (state_ != DeviceState::started) {
            return {SubmitResult::unavailable};
        }
        const auto link = endpoint_->link_snapshot();
        if (link.state != communication::EndpointState::running) {
            return {SubmitResult::unavailable};
        }
        return endpoint_->try_submit(frame, {.expires_at_us = expires_at_us,
                                             .required_session = link.session});
    }

private:
    k_mutex tx_lock_{};
};

static_assert(CONFIG_ROBOT_DM_MASTER_ID != CONFIG_ROBOT_DM_ID,
              "DM master and motor CAN IDs must differ");
#ifdef CONFIG_ROBOT_M3508
static_assert(CONFIG_ROBOT_DM_MASTER_ID != 0x200 + CONFIG_ROBOT_M3508_ID &&
              CONFIG_ROBOT_DM_ID != 0x200 + CONFIG_ROBOT_M3508_ID,
              "DM and DJI feedback CAN IDs must differ");
#endif
#ifdef CONFIG_ROBOT_M2006
static_assert(CONFIG_ROBOT_DM_MASTER_ID != 0x200 + CONFIG_ROBOT_M2006_ID &&
              CONFIG_ROBOT_DM_ID != 0x200 + CONFIG_ROBOT_M2006_ID,
              "DM and DJI feedback CAN IDs must differ");
#endif
#if defined(CONFIG_ROBOT_M3508) || defined(CONFIG_ROBOT_M2006)
static_assert(CONFIG_ROBOT_DM_MASTER_ID != 0x200 && CONFIG_ROBOT_DM_MASTER_ID != 0x1ff &&
              CONFIG_ROBOT_DM_ID != 0x200 && CONFIG_ROBOT_DM_ID != 0x1ff,
              "DM feedback ID must differ from DJI command IDs");
#endif

DMDevice registered_motor;
ROBOT_DEVICE_REGISTER(dm, registered_motor);

} // namespace

DM &registered_dm() { return registered_motor.motor; }
communication::Submission submit_dm(MitCommand command, uint64_t expires_at_us)
{
    return registered_motor.submit(command, expires_at_us);
}
communication::Submission submit_dm(MitSpecialCommand command, uint64_t expires_at_us)
{
    return registered_motor.submit(command, expires_at_us);
}

} // namespace robot::device::motor::dm
