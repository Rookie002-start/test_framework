#pragma once

#include "communication/submit_result.hpp"
#include "device/motor/dm/dm.hpp"

namespace robot::device::motor::dm {

#ifdef CONFIG_ROBOT_DM
communication::Submission submit_dm(MitCommand command, uint64_t expires_at_us);
communication::Submission submit_dm(MitSpecialCommand command, uint64_t expires_at_us);
#endif

} // namespace robot::device::motor::dm
