#pragma once

namespace robot::device::protocol {

enum class WireFormat { can, uart };

template<typename ProtocolTag>
struct ProtocolTraits;

} // namespace robot::device::protocol
