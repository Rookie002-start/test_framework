#include "communication/can/setup.hpp"

using namespace robot::communication;

namespace {

CAN_RX_REGISTER(can1, can1_rx, 0x123, 0x1fffffff, true);

} // namespace

bool read_extended_can1(CanEndpoint &endpoint, CanFrame &frame)
{
    return endpoint.read_latest(can1_rx, frame);
}
