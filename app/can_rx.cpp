#include "communication/can/setup.hpp"

namespace {

using namespace robot::communication;

CanFrame rx[CONFIG_ROBOT_CAN_RX_QUEUE_DEPTH];
CAN_RX_REGISTER(can1, standard_frames, 0, 0, false, rx);

} // namespace
