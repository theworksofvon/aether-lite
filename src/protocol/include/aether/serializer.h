#pragma once

#include "aether/packets.h"

#include <cstddef>
#include <cstdint>
#include <span>

namespace aether::protocol {

// Returns number of bytes written on success, 0 on failure
// (buffer too small, unknown target_type, payload_len out of range, etc.).
[[nodiscard]] size_t serialize(const CommandPacket&   pkt, std::span<uint8_t> out);
[[nodiscard]] size_t serialize(const TelemetryPacket& pkt, std::span<uint8_t> out);
[[nodiscard]] size_t serialize(const EventPacket&     pkt, std::span<uint8_t> out);

// Returns true on success.
// On failure, out is left in a partially-modified state (caller should discard).
[[nodiscard]] bool deserialize(std::span<const uint8_t> in, CommandPacket&   out);
[[nodiscard]] bool deserialize(std::span<const uint8_t> in, TelemetryPacket& out);
[[nodiscard]] bool deserialize(std::span<const uint8_t> in, EventPacket&     out);

// Peek the packet type without performing a full deserialization.
// Useful for radio_rx_task to route incoming frames.
[[nodiscard]] bool peek_packet_type(std::span<const uint8_t> in, PacketType& out);

} // namespace aether::protocol
