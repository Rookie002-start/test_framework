#pragma once

#include "device/protocol/frame.hpp"
#include "device/protocol/protocol_traits.hpp"

#include <string.h>

namespace robot::device::protocol {

enum class FrameError { header_checksum, length, frame_checksum };

template<typename ProtocolTag>
class StreamFramer {
    using Format = ProtocolTraits<ProtocolTag>;
    static_assert(Format::format == WireFormat::uart);
    static_assert(Format::header_size <= Format::prefix_size);

public:
    void reset() { used_ = 0; }

    // Frame views are valid only during on_frame. Callbacks may not reenter the framer.
    template<typename OnFrame, typename OnError>
    void consume(Bytes bytes, uint64_t received_at_us, OnFrame on_frame, OnError on_error)
    {
        for (size_t i = 0; i < bytes.size; ++i) {
            if (used_ == 0 && bytes[i] != Format::sync) {
                continue;
            }
            times_[used_] = received_at_us;
            buffer_[used_++] = bytes[i];
            while (used_ != 0) {
                if (buffer_[0] != Format::sync) {
                    discard(1);
                    continue;
                }
                if (used_ < Format::header_size) {
                    break;
                }
                const Bytes header{buffer_, Format::header_size};
                if (!Format::valid_header(header)) {
                    on_error(FrameError::header_checksum);
                    discard(1);
                    continue;
                }
                const size_t payload = Format::payload_length(header);
                if (payload > Format::max_payload) {
                    on_error(FrameError::length);
                    discard(1);
                    continue;
                }
                const size_t total = Format::prefix_size + payload + Format::tail_size;
                if (used_ < total) {
                    break;
                }
                const Bytes frame{buffer_, total};
                if (!Format::valid_frame(frame)) {
                    on_error(FrameError::frame_checksum);
                    discard(1);
                    continue;
                }
                on_frame(FrameView<ProtocolTag>{Format::command(frame), Format::sequence(header),
                                               {buffer_ + Format::prefix_size, payload}},
                         times_[total - 1]);
                discard(total);
            }
        }
    }

private:
    void discard(size_t size)
    {
        used_ -= size;
        memmove(buffer_, buffer_ + size, used_);
        memmove(times_, times_ + size, used_ * sizeof(times_[0]));
    }

    static constexpr size_t capacity = Format::prefix_size + Format::max_payload + Format::tail_size;
    uint8_t buffer_[capacity]{};
    uint64_t times_[capacity]{};
    size_t used_{};
};

} // namespace robot::device::protocol
