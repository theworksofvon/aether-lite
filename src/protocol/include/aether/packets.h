#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace aether::protocol {

inline constexpr uint8_t  PROTOCOL_VERSION   = 1;
inline constexpr size_t   MAX_RADIO_PAYLOAD  = 32;   // nRF24L01 single-frame limit
inline constexpr size_t   DRONE_ID_LEN       = 8;
inline constexpr size_t   GROUP_ID_LEN       = 8;
inline constexpr size_t   MAX_MULTI_TARGETS  = 3;
inline constexpr size_t   MAX_CMD_PAYLOAD    = 8;

enum class PacketType : uint8_t {
    Command   = 0x01,
    Telemetry = 0x02,
    Event     = 0x03,
};

enum class TargetType : uint8_t {
    Drone     = 0x00,
    Group     = 0x01,
    Broadcast = 0x02,
    Multi     = 0x03,
};

enum class CommandType : uint8_t {
    // V1 supported
    Ping         = 0x01,
    HealthCheck  = 0x02,
    SetMode      = 0x03,
    Hold         = 0x04,
    Rtl          = 0x05,
    // V1 unsupported but recognized so we can reply with unsupported_command
    Arm          = 0x10,
    Disarm       = 0x11,
    Takeoff      = 0x12,
    Land         = 0x13,
    GotoWaypoint = 0x14,
    Unknown      = 0xFF,
};

enum class EventStatus : uint8_t {
    Accepted  = 0x01,
    Completed = 0x02,
    Failed    = 0x03,
};

enum class FailureReason : uint8_t {
    None               = 0x00,
    InvalidCommand     = 0x01,
    UnsupportedCommand = 0x02,
    NotTargeted        = 0x03,
    NoFcConnection     = 0x04,
    UnknownMode        = 0x05,
    RadioError         = 0x06,
    FcCommandFailed    = 0x07,
    AuthFailed         = 0x08,
};

struct DroneId {
    std::array<char, DRONE_ID_LEN> bytes{};

    static DroneId from_string(std::string_view s);
    [[nodiscard]] std::string_view view() const;
    bool operator==(const DroneId&) const = default;
};

struct GroupId {
    std::array<char, GROUP_ID_LEN> bytes{};

    static GroupId from_string(std::string_view s);
    [[nodiscard]] std::string_view view() const;
    bool operator==(const GroupId&) const = default;
};

struct CommandPacket {
    uint8_t      protocol_version = PROTOCOL_VERSION;
    uint32_t     command_id       = 0;
    uint32_t     timestamp        = 0;
    TargetType   target_type      = TargetType::Broadcast;
    CommandType  command_type     = CommandType::Ping;

    // Target — interpretation depends on target_type:
    //   Drone     -> drone_target
    //   Group     -> group_target
    //   Broadcast -> ignored
    //   Multi     -> multi_targets[0..multi_targets_count)
    DroneId      drone_target{};
    GroupId      group_target{};
    std::array<DroneId, MAX_MULTI_TARGETS> multi_targets{};
    uint8_t      multi_targets_count = 0;

    // Opaque payload (e.g. set_mode target mode id). Interpretation belongs to
    // the command handler, not the protocol layer.
    std::array<uint8_t, MAX_CMD_PAYLOAD> payload{};
    uint8_t      payload_len      = 0;
};

enum TelemetryField : uint16_t {
    TelemField_Battery      = 1u << 0,
    TelemField_GpsFix       = 1u << 1,
    TelemField_Lat          = 1u << 2,
    TelemField_Lon          = 1u << 3,
    TelemField_Alt          = 1u << 4,
    TelemField_Roll         = 1u << 5,
    TelemField_Pitch        = 1u << 6,
    TelemField_Yaw          = 1u << 7,
    TelemField_MissionState = 1u << 8,
};

struct TelemetryPacket {
    uint8_t   protocol_version = PROTOCOL_VERSION;
    DroneId   drone_id{};
    uint32_t  timestamp        = 0;
    bool      fc_connected     = false;
    bool      radio_connected  = false;
    uint8_t   mode             = 0;   // FC mode enum (raw MAVLink custom mode byte)

    // Bitmask of TelemetryField values indicating which optional fields are
    // populated. Wire format only carries those fields.
    uint16_t  optional_mask    = 0;

    float    battery_voltage  = 0.0f;   // volts
    uint8_t  gps_fix          = 0;
    int32_t  lat              = 0;      // degrees * 1e7
    int32_t  lon              = 0;      // degrees * 1e7
    int32_t  alt              = 0;      // millimeters above MSL
    int16_t  roll             = 0;      // centidegrees
    int16_t  pitch            = 0;      // centidegrees
    int16_t  yaw              = 0;      // centidegrees
    uint8_t  mission_state    = 0;
};

struct EventPacket {
    uint8_t        protocol_version = PROTOCOL_VERSION;
    DroneId        drone_id{};
    uint32_t       command_id       = 0;
    CommandType    command_type     = CommandType::Ping;
    EventStatus    status           = EventStatus::Failed;
    uint32_t       timestamp        = 0;
    FailureReason  reason           = FailureReason::None;
};

} // namespace aether::protocol
