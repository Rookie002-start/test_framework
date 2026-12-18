#include "device/motor/dji/c620_current_group.hpp"

#include "communication/endpoint_storage.hpp"
#include "device/motor/dji/protocol/c620.hpp"
#include "device/motor/dji/protocol/c610.hpp"
#include "device/protocol/encoder.hpp"

namespace robot::device::motor::dji {

using communication::ControlLock;

void C620CurrentGroup::connect(communication::CanEndpoint &endpoint,
                               communication::TxCompletionReceiver *receiver)
{
    ControlLock guard(lock_, K_FOREVER);
    clear_requests_locked();
    pending_ = false;
    has_completion_ = false;
    endpoint_ = &endpoint;
    receiver_ = receiver;
    link_ = endpoint.link_snapshot();
}

void C620CurrentGroup::disconnect()
{
    ControlLock guard(lock_, K_FOREVER);
    clear_requests_locked();
    pending_ = false;
    has_completion_ = false;
    endpoint_ = nullptr;
    receiver_ = nullptr;
}

bool C620CurrentGroup::refresh_link()
{
    if (!endpoint_) {
        return false;
    }
    const auto link = endpoint_->link_snapshot();
    const bool running = link.state == communication::EndpointState::running;
    if (!running || link.session != link_.session || link.faults != link_.faults) {
        clear_requests_locked();
    }
    link_ = link;
    return running;
}

void C620CurrentGroup::link_changed()
{
    ControlLock guard(lock_, K_FOREVER);
    refresh_link();
}

bool C620CurrentGroup::set_current_units(uint8_t motor_id, int current_units, uint64_t expires_at_us)
{
    ControlLock guard(lock_, K_FOREVER);
    const unsigned first = group_ == C620Group::ids_1_to_4 ? 1 : 5;
    if (motor_id < first || motor_id >= first + 4 ||
        !(c610_slots_[motor_id - first] ? valid_c610_current_units(current_units) :
                                        valid_current_units(current_units)) ||
        expires_at_us == 0 || !refresh_link()) {
        return false;
    }
    requests_[motor_id - first] = {static_cast<int16_t>(current_units), expires_at_us};
    return true;
}

void C620CurrentGroup::set_c610_slot(uint8_t motor_id)
{
    ControlLock guard(lock_, K_FOREVER);
    const unsigned first = group_ == C620Group::ids_1_to_4 ? 1 : 5;
    if (motor_id >= first && motor_id < first + 4) {
        c610_slots_[motor_id - first] = true;
        requests_[motor_id - first] = {};
    }
}

void C620CurrentGroup::clear_request(uint8_t motor_id)
{
    ControlLock guard(lock_, K_FOREVER);
    const unsigned first = group_ == C620Group::ids_1_to_4 ? 1 : 5;
    if (motor_id >= first && motor_id < first + 4) {
        requests_[motor_id - first] = {};
    }
}

void C620CurrentGroup::clear_requests()
{
    ControlLock guard(lock_, K_FOREVER);
    clear_requests_locked();
}

void C620CurrentGroup::clear_requests_locked()
{
    for (auto &request : requests_) {
        request = {};
    }
}

communication::Submission C620CurrentGroup::submit(uint64_t now_us)
{
    using communication::SubmitResult;
    ControlLock guard(lock_, K_FOREVER);
    if (!refresh_link()) {
        return {SubmitResult::unavailable};
    }
    if (pending_) {
        return {SubmitResult::busy};
    }
    GroupCurrent packet{};
    communication::TxOptions options{.receiver = receiver_, .required_session = link_.session};
    for (size_t slot = 0; slot < 4; ++slot) {
        const auto request = requests_[slot];
        if (request.expires_at_us <= now_us) {
            continue;
        }
        packet.slots[slot] = request.current_units;
        if (options.expires_at_us == 0 || request.expires_at_us < options.expires_at_us) {
            options.expires_at_us = request.expires_at_us;
        }
    }
    CanFrame frame{};
    const auto id = group_ == C620Group::ids_1_to_4 ? 0x200 : 0x1ff;
    if (protocol::encode(packet, id, frame) != protocol::Status::ok) {
        return {SubmitResult::invalid};
    }
    const auto submission = endpoint_->try_submit(frame, options);
    if (submission.result == SubmitResult::accepted) {
        pending_ticket_ = submission.ticket;
        pending_ = true;
    }
    return submission;
}

bool C620CurrentGroup::accept_completion(const communication::TxCompletion &completion)
{
    ControlLock guard(lock_, K_FOREVER);
    if (!pending_ || completion.ticket != pending_ticket_) {
        return false;
    }
    completion_ = completion;
    has_completion_ = true;
    pending_ = false;
    return true;
}

bool C620CurrentGroup::latest_completion(communication::TxCompletion &completion) const
{
    ControlLock guard(lock_, K_FOREVER);
    if (!has_completion_) {
        return false;
    }
    completion = completion_;
    return true;
}

} // namespace robot::device::motor::dji
