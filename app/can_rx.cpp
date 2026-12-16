#include "communication/can/setup.hpp"

#include <zephyr/devicetree.h>

#if DT_NODE_HAS_STATUS(DT_CHOSEN(zephyr_canbus), okay)
namespace {

using namespace robot::communication;

CanFrame rx[CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH];
CAN_RX_REGISTER(can1, standard_frames, 0, 0, false, rx);

} // namespace
#endif
