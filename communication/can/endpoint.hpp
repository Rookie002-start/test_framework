#pragma once

#include "common/can_frame.hpp"
#include "communication/submit_result.hpp"

namespace robot::communication {

using ::robot::CanFrame;
using ::robot::CanState;

struct CanStats {
    uint32_t rx_dropped;
    uint32_t tx_completed;
    uint32_t tx_failed;
};

// Nonblocking thread APIs for classic CAN data frames.
SubmitResult try_send_can(const CanFrame &frame);
bool try_receive_can(CanFrame &frame);
CanState can_state();
CanStats can_stats();

} // namespace robot::communication
