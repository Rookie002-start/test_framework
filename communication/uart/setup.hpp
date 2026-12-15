#pragma once

namespace robot::drivers {
class ZephyrUart;
} // namespace robot::drivers

namespace robot::communication {

// Start in one thread before exposing the endpoint. The port must outlive it.
int start_uart(drivers::ZephyrUart &port);

} // namespace robot::communication
