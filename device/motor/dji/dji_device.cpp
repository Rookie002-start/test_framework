#include "device/motor/can_motor_device.hpp"
#include "device/manager/device_registry.hpp"
#include "device/motor/dji/c620_current_group.hpp"
#include "device/motor/dji/m2006/m2006.hpp"
#include "device/motor/dji/m3508/m3508.hpp"
#include "device/motor/dji/protocol/c620.hpp"

#include <zephyr/devicetree.h>

static_assert(DT_PROP(DT_CHOSEN(zephyr_canbus), bitrate) == 1000000,
              "C610/C620 require a 1 Mbit/s CAN bus");

namespace robot::device::motor::dji {
namespace {

// Both ESC types use the same group frame IDs. Each group has exactly one
// registered sender so mixed ESCs do not overwrite each other's commands.
struct SharedGroup {
    explicit SharedGroup(C620Group kind) : group(kind) {}

    void attach(communication::CanEndpoint &endpoint)
    {
        if (owners++ == 0) {
#ifdef CONFIG_ROBOT_M2006
            group.set_c610_slot(CONFIG_ROBOT_M2006_ID);
#endif
            completion.attach();
            group.connect(endpoint, &completion);
        }
    }

    void detach(uint8_t id)
    {
        group.clear_request(id);
        if (--owners == 0) {
            group.disconnect();
            completion.detach();
        }
    }

    C620CurrentGroup group;
    unsigned owners{}; // DeviceManager serializes lifecycle operations.
    communication::TxCompletionReceiver completion{
        [](void *context, const communication::TxCompletion &result) {
            static_cast<SharedGroup *>(context)->group.accept_completion(result);
        }, this};
};

SharedGroup low{C620Group::ids_1_to_4};
SharedGroup high{C620Group::ids_5_to_8};

SharedGroup &group_for(unsigned id) { return id <= 4 ? low : high; }

template<typename Motor, typename Config>
class DjiDevice final : public CanMotorDevice<Motor> {
public:
    DjiDevice(Config config, const communication::CanRxRegistration &route)
        : CanMotorDevice<Motor>(config, route), id_(config.id), group_(group_for(id_)) {}

    int start() override
    {
        const int status = CanMotorDevice<Motor>::start();
        if (status == 0) {
            group_.attach(*this->endpoint_);
        }
        return status;
    }

    int stop() override
    {
        group_.detach(id_);
        return CanMotorDevice<Motor>::stop();
    }

private:
    const uint8_t id_;
    SharedGroup &group_;
};

#ifdef CONFIG_ROBOT_M3508
CAN_RX_REGISTER_DIRECT(can1, m3508_feedback, feedback_id(CONFIG_ROBOT_M3508_ID), 0x7ff, false);
DjiDevice<M3508, M3508Config> m3508{{CONFIG_ROBOT_M3508_ID}, m3508_feedback};
ROBOT_DEVICE_REGISTER(m3508, m3508);
#endif

#ifdef CONFIG_ROBOT_M2006
CAN_RX_REGISTER_DIRECT(can1, m2006_feedback, feedback_id(CONFIG_ROBOT_M2006_ID), 0x7ff, false);
DjiDevice<M2006, M2006Config> m2006{{CONFIG_ROBOT_M2006_ID}, m2006_feedback};
ROBOT_DEVICE_REGISTER(m2006, m2006);
#endif

#if defined(CONFIG_ROBOT_M3508) && defined(CONFIG_ROBOT_M2006)
static_assert(CONFIG_ROBOT_M3508_ID != CONFIG_ROBOT_M2006_ID, "DJI ESC IDs must be unique per bus");
#endif

} // namespace

#ifdef CONFIG_ROBOT_M3508
M3508 &registered_m3508() { return m3508.motor; }
C620CurrentGroup &registered_c620_group() { return group_for(CONFIG_ROBOT_M3508_ID).group; }
#endif
#ifdef CONFIG_ROBOT_M2006
M2006 &registered_m2006() { return m2006.motor; }
C620CurrentGroup &registered_c610_group() { return group_for(CONFIG_ROBOT_M2006_ID).group; }
#endif

} // namespace robot::device::motor::dji
