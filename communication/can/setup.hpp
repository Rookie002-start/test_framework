#pragma once

namespace robot::drivers {
class ZephyrCan;
struct CanFilter;
} // namespace robot::drivers

namespace robot::communication {

// Start in one thread before exposing the endpoint. The controller must outlive it.
int start_can(drivers::ZephyrCan &controller, drivers::CanFilter filter, bool loopback = false);

} // namespace robot::communication
