#include "device/motor/dji/c620_current_group.hpp"

#include "device/motor/dji/protocol/c620.hpp"
#include "device/protocol/encoder.hpp"

namespace robot::device::motor::dji {

bool C620CurrentGroup::set_current_units(uint8_t motor_id, int current_units, uint64_t expires_at_us)
{
    const unsigned first = group_ == C620Group::ids_1_to_4 ? 1 : 5;
    if (motor_id < first || motor_id >= first + 4 || !valid_current_units(current_units) ||
        expires_at_us == 0) {
        return false;
    }
    requests_[motor_id - first] = {static_cast<int16_t>(current_units), expires_at_us};
    return true;
}

void C620CurrentGroup::clear_requests()
{
    for (auto &request : requests_) {
        request = {};
    }
}

communication::Submission C620CurrentGroup::submit(uint64_t now_us)
{
    using communication::SubmitResult;
    if (pending_) {
        return {SubmitResult::busy};
    }
    if (endpoint_.state() != communication::EndpointState::running) {
        clear_requests();
        return {SubmitResult::unavailable};
    }
    GroupCurrent packet{};
    communication::TxOptions options{};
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
    const auto submission = endpoint_.try_submit(frame, options);
    if (submission.result == SubmitResult::accepted) {
        pending_ticket_ = submission.ticket;
        pending_ = true;
    }
    return submission;
}

bool C620CurrentGroup::accept_completion(const communication::TxCompletion &completion)
{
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
    if (!has_completion_) {
        return false;
    }
    completion = completion_;
    return true;
}

} // namespace robot::device::motor::dji
