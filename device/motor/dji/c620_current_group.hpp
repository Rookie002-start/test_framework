#pragma once

#include "communication/can/endpoint.hpp"

#include <zephyr/kernel.h>

namespace robot::device::motor::dji {

enum class C620Group { ids_1_to_4, ids_5_to_8 };

// One owner per endpoint and command group. C610 and C620 share frame IDs;
// C610 slots use their own current limit. Methods serialize command staging,
// submission, and completion delivery from the communication service.
class C620CurrentGroup {
public:
    explicit C620CurrentGroup(C620Group group) : group_(group) { k_mutex_init(&lock_); }
    C620CurrentGroup(communication::CanEndpoint &endpoint, C620Group group)
        : C620CurrentGroup(group) { connect(endpoint); }
    C620CurrentGroup(const C620CurrentGroup &) = delete;
    C620CurrentGroup &operator=(const C620CurrentGroup &) = delete;

    void connect(communication::CanEndpoint &endpoint,
                 communication::TxCompletionReceiver *receiver = nullptr);
    void disconnect();
    void link_changed();
    void set_c610_slot(uint8_t motor_id);
    void clear_request(uint8_t motor_id);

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

    bool refresh_link();
    void clear_requests_locked();

    communication::CanEndpoint *endpoint_{};
    communication::TxCompletionReceiver *receiver_{};
    communication::LinkSnapshot link_{};
    const C620Group group_;
    mutable k_mutex lock_{};
    Request requests_[4]{};
    bool c610_slots_[4]{};
    communication::TxTicket pending_ticket_{};
    communication::TxCompletion completion_{};
    bool pending_{};
    bool has_completion_{};
};

#ifdef CONFIG_ROBOT_M3508
C620CurrentGroup &registered_c620_group();
#endif
#ifdef CONFIG_ROBOT_M2006
C620CurrentGroup &registered_c610_group();
#endif

} // namespace robot::device::motor::dji
