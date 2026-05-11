#include "aether/serializer.h"

#include <algorithm>
#include <cstring>

namespace aether::protocol {

namespace {

// Wire format is little-endian. ESP32 is little-endian, so a memcpy is a no-op
// reinterpret on this platform — but the helpers keep the contract explicit so
// the format is portable if a non-LE peer ever shows up.

class Writer {
public:
    explicit Writer(std::span<uint8_t> buf) : buf_(buf) {}

    [[nodiscard]] bool put_u8(uint8_t v) {
        if (off_ + 1 > buf_.size()) return false;
        buf_[off_++] = v;
        return true;
    }
    [[nodiscard]] bool put_u16(uint16_t v) {
        if (off_ + 2 > buf_.size()) return false;
        buf_[off_++] = static_cast<uint8_t>(v & 0xFF);
        buf_[off_++] = static_cast<uint8_t>((v >> 8) & 0xFF);
        return true;
    }
    [[nodiscard]] bool put_u32(uint32_t v) {
        if (off_ + 4 > buf_.size()) return false;
        buf_[off_++] = static_cast<uint8_t>(v & 0xFF);
        buf_[off_++] = static_cast<uint8_t>((v >>  8) & 0xFF);
        buf_[off_++] = static_cast<uint8_t>((v >> 16) & 0xFF);
        buf_[off_++] = static_cast<uint8_t>((v >> 24) & 0xFF);
        return true;
    }
    [[nodiscard]] bool put_i16(int16_t v) { return put_u16(static_cast<uint16_t>(v)); }
    [[nodiscard]] bool put_i32(int32_t v) { return put_u32(static_cast<uint32_t>(v)); }
    [[nodiscard]] bool put_f32(float v) {
        uint32_t bits;
        std::memcpy(&bits, &v, sizeof(bits));
        return put_u32(bits);
    }
    [[nodiscard]] bool put_bytes(std::span<const uint8_t> b) {
        if (off_ + b.size() > buf_.size()) return false;
        std::copy(b.begin(), b.end(), buf_.begin() + off_);
        off_ += b.size();
        return true;
    }
    [[nodiscard]] bool put_chars(std::span<const char> b) {
        if (off_ + b.size() > buf_.size()) return false;
        std::memcpy(buf_.data() + off_, b.data(), b.size());
        off_ += b.size();
        return true;
    }

    [[nodiscard]] size_t offset() const { return off_; }

private:
    std::span<uint8_t> buf_;
    size_t off_ = 0;
};

class Reader {
public:
    explicit Reader(std::span<const uint8_t> buf) : buf_(buf) {}

    [[nodiscard]] bool get_u8(uint8_t& v) {
        if (off_ + 1 > buf_.size()) return false;
        v = buf_[off_++];
        return true;
    }
    [[nodiscard]] bool get_u16(uint16_t& v) {
        if (off_ + 2 > buf_.size()) return false;
        v  =  static_cast<uint16_t>(buf_[off_]);
        v |= (static_cast<uint16_t>(buf_[off_ + 1]) << 8);
        off_ += 2;
        return true;
    }
    [[nodiscard]] bool get_u32(uint32_t& v) {
        if (off_ + 4 > buf_.size()) return false;
        v  =  static_cast<uint32_t>(buf_[off_]);
        v |= (static_cast<uint32_t>(buf_[off_ + 1]) <<  8);
        v |= (static_cast<uint32_t>(buf_[off_ + 2]) << 16);
        v |= (static_cast<uint32_t>(buf_[off_ + 3]) << 24);
        off_ += 4;
        return true;
    }
    [[nodiscard]] bool get_i16(int16_t& v) {
        uint16_t u;
        if (!get_u16(u)) return false;
        v = static_cast<int16_t>(u);
        return true;
    }
    [[nodiscard]] bool get_i32(int32_t& v) {
        uint32_t u;
        if (!get_u32(u)) return false;
        v = static_cast<int32_t>(u);
        return true;
    }
    [[nodiscard]] bool get_f32(float& v) {
        uint32_t bits;
        if (!get_u32(bits)) return false;
        std::memcpy(&v, &bits, sizeof(v));
        return true;
    }
    [[nodiscard]] bool get_chars(std::span<char> out) {
        if (off_ + out.size() > buf_.size()) return false;
        std::memcpy(out.data(), buf_.data() + off_, out.size());
        off_ += out.size();
        return true;
    }
    [[nodiscard]] bool get_bytes(std::span<uint8_t> out) {
        if (off_ + out.size() > buf_.size()) return false;
        std::copy_n(buf_.begin() + off_, out.size(), out.begin());
        off_ += out.size();
        return true;
    }

    [[nodiscard]] size_t offset() const { return off_; }
    [[nodiscard]] size_t remaining() const { return buf_.size() - off_; }

private:
    std::span<const uint8_t> buf_;
    size_t off_ = 0;
};

} // anonymous namespace

// ---------- DroneId / GroupId ----------

namespace {

template <size_t N>
void copy_id_from(std::array<char, N>& dst, std::string_view s) {
    dst.fill(0);
    const size_t n = std::min(s.size(), N);
    std::memcpy(dst.data(), s.data(), n);
}

template <size_t N>
std::string_view id_view(const std::array<char, N>& src) {
    const auto* nul = static_cast<const char*>(std::memchr(src.data(), 0, N));
    const size_t len = nul ? static_cast<size_t>(nul - src.data()) : N;
    return std::string_view(src.data(), len);
}

} // anonymous namespace

DroneId DroneId::from_string(std::string_view s) {
    DroneId id;
    copy_id_from(id.bytes, s);
    return id;
}
std::string_view DroneId::view() const { return id_view(bytes); }

GroupId GroupId::from_string(std::string_view s) {
    GroupId id;
    copy_id_from(id.bytes, s);
    return id;
}
std::string_view GroupId::view() const { return id_view(bytes); }

// ---------- peek ----------

bool peek_packet_type(std::span<const uint8_t> in, PacketType& out) {
    // Header byte 0 = protocol_version, byte 1 = packet_type.
    if (in.size() < 2) return false;
    out = static_cast<PacketType>(in[1]);
    return true;
}

// ---------- Command ----------

size_t serialize(const CommandPacket& pkt, std::span<uint8_t> out) {
    if (pkt.payload_len > MAX_CMD_PAYLOAD) return 0;
    if (pkt.target_type == TargetType::Multi &&
        pkt.multi_targets_count > MAX_MULTI_TARGETS) return 0;

    Writer w(out);
    if (!w.put_u8(pkt.protocol_version)) return 0;
    if (!w.put_u8(static_cast<uint8_t>(PacketType::Command))) return 0;
    if (!w.put_u8(static_cast<uint8_t>(pkt.target_type))) return 0;
    if (!w.put_u8(static_cast<uint8_t>(pkt.command_type))) return 0;
    if (!w.put_u32(pkt.command_id)) return 0;
    if (!w.put_u32(pkt.timestamp)) return 0;

    switch (pkt.target_type) {
    case TargetType::Drone:
        if (!w.put_chars(pkt.drone_target.bytes)) return 0;
        break;
    case TargetType::Group:
        if (!w.put_chars(pkt.group_target.bytes)) return 0;
        break;
    case TargetType::Broadcast:
        break;
    case TargetType::Multi:
        if (!w.put_u8(pkt.multi_targets_count)) return 0;
        for (uint8_t i = 0; i < pkt.multi_targets_count; ++i) {
            if (!w.put_chars(pkt.multi_targets[i].bytes)) return 0;
        }
        break;
    default:
        return 0;
    }

    if (!w.put_u8(pkt.payload_len)) return 0;
    if (pkt.payload_len > 0) {
        if (!w.put_bytes(std::span<const uint8_t>(pkt.payload.data(), pkt.payload_len))) return 0;
    }
    return w.offset();
}

bool deserialize(std::span<const uint8_t> in, CommandPacket& out) {
    Reader r(in);
    uint8_t ptype_raw{};
    uint8_t ttype_raw{};
    uint8_t ctype_raw{};
    if (!r.get_u8(out.protocol_version)) return false;
    if (!r.get_u8(ptype_raw)) return false;
    if (ptype_raw != static_cast<uint8_t>(PacketType::Command)) return false;
    if (!r.get_u8(ttype_raw)) return false;
    if (!r.get_u8(ctype_raw)) return false;
    if (!r.get_u32(out.command_id)) return false;
    if (!r.get_u32(out.timestamp)) return false;

    out.target_type  = static_cast<TargetType>(ttype_raw);
    out.command_type = static_cast<CommandType>(ctype_raw);

    switch (out.target_type) {
    case TargetType::Drone:
        if (!r.get_chars(out.drone_target.bytes)) return false;
        break;
    case TargetType::Group:
        if (!r.get_chars(out.group_target.bytes)) return false;
        break;
    case TargetType::Broadcast:
        break;
    case TargetType::Multi:
        if (!r.get_u8(out.multi_targets_count)) return false;
        if (out.multi_targets_count > MAX_MULTI_TARGETS) return false;
        for (uint8_t i = 0; i < out.multi_targets_count; ++i) {
            if (!r.get_chars(out.multi_targets[i].bytes)) return false;
        }
        break;
    default:
        return false;
    }

    if (!r.get_u8(out.payload_len)) return false;
    if (out.payload_len > MAX_CMD_PAYLOAD) return false;
    if (out.payload_len > 0) {
        if (!r.get_bytes(std::span<uint8_t>(out.payload.data(), out.payload_len))) return false;
    }
    return true;
}

// ---------- Telemetry ----------

size_t serialize(const TelemetryPacket& pkt, std::span<uint8_t> out) {
    Writer w(out);
    if (!w.put_u8(pkt.protocol_version)) return 0;
    if (!w.put_u8(static_cast<uint8_t>(PacketType::Telemetry))) return 0;
    if (!w.put_chars(pkt.drone_id.bytes)) return 0;
    if (!w.put_u32(pkt.timestamp)) return 0;

    uint8_t flags = 0;
    if (pkt.fc_connected)    flags |= 0x01;
    if (pkt.radio_connected) flags |= 0x02;
    if (!w.put_u8(flags)) return 0;
    if (!w.put_u8(pkt.mode)) return 0;
    if (!w.put_u16(pkt.optional_mask)) return 0;

    const uint16_t m = pkt.optional_mask;
    if ((m & TelemField_Battery)      && !w.put_f32(pkt.battery_voltage)) return 0;
    if ((m & TelemField_GpsFix)       && !w.put_u8(pkt.gps_fix))          return 0;
    if ((m & TelemField_Lat)          && !w.put_i32(pkt.lat))             return 0;
    if ((m & TelemField_Lon)          && !w.put_i32(pkt.lon))             return 0;
    if ((m & TelemField_Alt)          && !w.put_i32(pkt.alt))             return 0;
    if ((m & TelemField_Roll)         && !w.put_i16(pkt.roll))            return 0;
    if ((m & TelemField_Pitch)        && !w.put_i16(pkt.pitch))           return 0;
    if ((m & TelemField_Yaw)          && !w.put_i16(pkt.yaw))             return 0;
    if ((m & TelemField_MissionState) && !w.put_u8(pkt.mission_state))    return 0;
    return w.offset();
}

bool deserialize(std::span<const uint8_t> in, TelemetryPacket& out) {
    Reader r(in);
    uint8_t ptype_raw{};
    uint8_t flags{};
    if (!r.get_u8(out.protocol_version)) return false;
    if (!r.get_u8(ptype_raw)) return false;
    if (ptype_raw != static_cast<uint8_t>(PacketType::Telemetry)) return false;
    if (!r.get_chars(out.drone_id.bytes)) return false;
    if (!r.get_u32(out.timestamp)) return false;
    if (!r.get_u8(flags)) return false;
    out.fc_connected    = (flags & 0x01) != 0;
    out.radio_connected = (flags & 0x02) != 0;
    if (!r.get_u8(out.mode)) return false;
    if (!r.get_u16(out.optional_mask)) return false;

    const uint16_t m = out.optional_mask;
    if ((m & TelemField_Battery)      && !r.get_f32(out.battery_voltage)) return false;
    if ((m & TelemField_GpsFix)       && !r.get_u8(out.gps_fix))          return false;
    if ((m & TelemField_Lat)          && !r.get_i32(out.lat))             return false;
    if ((m & TelemField_Lon)          && !r.get_i32(out.lon))             return false;
    if ((m & TelemField_Alt)          && !r.get_i32(out.alt))             return false;
    if ((m & TelemField_Roll)         && !r.get_i16(out.roll))            return false;
    if ((m & TelemField_Pitch)        && !r.get_i16(out.pitch))           return false;
    if ((m & TelemField_Yaw)          && !r.get_i16(out.yaw))             return false;
    if ((m & TelemField_MissionState) && !r.get_u8(out.mission_state))    return false;
    return true;
}

// ---------- Event ----------

size_t serialize(const EventPacket& pkt, std::span<uint8_t> out) {
    Writer w(out);
    if (!w.put_u8(pkt.protocol_version)) return 0;
    if (!w.put_u8(static_cast<uint8_t>(PacketType::Event))) return 0;
    if (!w.put_chars(pkt.drone_id.bytes)) return 0;
    if (!w.put_u32(pkt.command_id)) return 0;
    if (!w.put_u8(static_cast<uint8_t>(pkt.command_type))) return 0;
    if (!w.put_u8(static_cast<uint8_t>(pkt.status))) return 0;
    if (!w.put_u32(pkt.timestamp)) return 0;
    if (!w.put_u8(static_cast<uint8_t>(pkt.reason))) return 0;
    return w.offset();
}

bool deserialize(std::span<const uint8_t> in, EventPacket& out) {
    Reader r(in);
    uint8_t ptype_raw{};
    uint8_t ctype_raw{};
    uint8_t status_raw{};
    uint8_t reason_raw{};
    if (!r.get_u8(out.protocol_version)) return false;
    if (!r.get_u8(ptype_raw)) return false;
    if (ptype_raw != static_cast<uint8_t>(PacketType::Event)) return false;
    if (!r.get_chars(out.drone_id.bytes)) return false;
    if (!r.get_u32(out.command_id)) return false;
    if (!r.get_u8(ctype_raw)) return false;
    if (!r.get_u8(status_raw)) return false;
    if (!r.get_u32(out.timestamp)) return false;
    if (!r.get_u8(reason_raw)) return false;
    out.command_type = static_cast<CommandType>(ctype_raw);
    out.status       = static_cast<EventStatus>(status_raw);
    out.reason       = static_cast<FailureReason>(reason_raw);
    return true;
}

} // namespace aether::protocol
