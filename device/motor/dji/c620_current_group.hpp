#pragma once

#include "communication/can/endpoint.hpp"

namespace robot::device::motor::dji {

enum class C620Group { ids_1_to_4, ids_5_to_8 };

// One owner per endpoint and command group. The owner serializes all methods.
class C620CurrentGroup {
public:
    C620CurrentGroup(communication::CanEndpoint &endpoint, C620Group group)
        : endpoint_(endpoint), group_(group) {}

    bool set_current_units(uint8_t motor_id, int current_units, uint64_t expires_at_us);
    void clear_requests();
    communication::Submission submit(uint64_t now_us);
    bool accept_completion(const communication::TxCompletion &completion);
    bool latest_completion(communication::TxCompletion &completion) const;

private:
    struct Request {
        int16_t current_units;
        uint64_t expires_at_us;
    };

    communication::CanEndpoint &endpoint_;
    C620Group group_;
    Request requests_[4]{};
    communication::TxTicket pending_ticket_{};
    communication::TxCompletion completion_{};
    bool pending_{};
    bool has_completion_{};
};

} // namespace robot::device::motor::dji
