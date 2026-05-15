#include "aether/serializer.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <span>
#include <string_view>

namespace protocol = aether::protocol;

namespace {

void fail(std::string_view message) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
}

void expect(bool condition, std::string_view message) {
    if (!condition) {
        fail(message);
    }
}

template <typename T>
void expect_eq(const T& actual, const T& expected, std::string_view message) {
    if (!(actual == expected)) {
        fail(message);
    }
}

void expect_float_eq(float actual, float expected, std::string_view message) {
    if (std::fabs(actual - expected) > 0.0001f) {
        fail(message);
    }
}

void test_drone_and_group_id_views() {
    const auto drone = protocol::DroneId::from_string("AE-01");
    const auto group = protocol::GroupId::from_string("alpha");

    expect_eq(drone.view(), std::string_view("AE-01"), "drone id view should trim zero padding");
    expect_eq(group.view(), std::string_view("alpha"), "group id view should trim zero padding");
}

void test_command_round_trip_drone_target() {
    protocol::CommandPacket input{
        .command_id = 1001,
        .timestamp = 12345678,
        .target_type = protocol::TargetType::Drone,
        .command_type = protocol::CommandType::SetMode,
        .drone_target = protocol::DroneId::from_string("AE-01"),
        .payload = {0x03, 0x2A, 0x7F},
        .payload_len = 3,
    };

    std::array<uint8_t, protocol::MAX_RADIO_PAYLOAD> buffer{};
    const auto bytes = protocol::serialize(input, buffer);
    expect(bytes > 0, "drone command should serialize");

    protocol::PacketType packet_type{};
    expect(protocol::peek_packet_type(std::span(buffer.data(), bytes), packet_type), "peek should succeed");
    expect_eq(packet_type, protocol::PacketType::Command, "peek should report command packet");

    protocol::CommandPacket output{};
    expect(protocol::deserialize(std::span(buffer.data(), bytes), output), "drone command should deserialize");
    expect_eq(output.protocol_version, protocol::PROTOCOL_VERSION, "command protocol version should round-trip");
    expect_eq(output.command_id, input.command_id, "command_id should round-trip");
    expect_eq(output.timestamp, input.timestamp, "timestamp should round-trip");
    expect_eq(output.target_type, input.target_type, "target type should round-trip");
    expect_eq(output.command_type, input.command_type, "command type should round-trip");
    expect_eq(output.drone_target, input.drone_target, "drone target should round-trip");
    expect_eq(output.payload_len, input.payload_len, "payload length should round-trip");
    expect_eq(output.payload[0], input.payload[0], "payload[0] should round-trip");
    expect_eq(output.payload[1], input.payload[1], "payload[1] should round-trip");
    expect_eq(output.payload[2], input.payload[2], "payload[2] should round-trip");
}

void test_command_round_trip_multi_target() {
    protocol::CommandPacket input{
        .command_id = 77,
        .timestamp = 9001,
        .target_type = protocol::TargetType::Multi,
        .command_type = protocol::CommandType::HealthCheck,
        .multi_targets = {
            protocol::DroneId::from_string("AE-01"),
            protocol::DroneId::from_string("AE-02"),
            protocol::DroneId::from_string("AE-03"),
        },
        .multi_targets_count = 3,
    };

    std::array<uint8_t, 64> buffer{};
    const auto bytes = protocol::serialize(input, buffer);
    expect(bytes > 0, "multi-target command should serialize");

    protocol::CommandPacket output{};
    expect(protocol::deserialize(std::span(buffer.data(), bytes), output), "multi-target command should deserialize");
    expect_eq(output.multi_targets_count, input.multi_targets_count, "multi target count should round-trip");
    expect_eq(output.multi_targets[0], input.multi_targets[0], "multi target[0] should round-trip");
    expect_eq(output.multi_targets[1], input.multi_targets[1], "multi target[1] should round-trip");
    expect_eq(output.multi_targets[2], input.multi_targets[2], "multi target[2] should round-trip");
}

void test_command_rejects_invalid_lengths() {
    protocol::CommandPacket oversized_payload{
        .target_type = protocol::TargetType::Broadcast,
        .command_type = protocol::CommandType::Ping,
        .payload_len = static_cast<uint8_t>(protocol::MAX_CMD_PAYLOAD + 1),
    };

    std::array<uint8_t, 64> buffer{};
    expect_eq(protocol::serialize(oversized_payload, buffer), static_cast<size_t>(0),
        "command serializer should reject oversized payload_len");

    protocol::CommandPacket oversized_multi{
        .target_type = protocol::TargetType::Multi,
        .command_type = protocol::CommandType::Ping,
        .multi_targets_count = static_cast<uint8_t>(protocol::MAX_MULTI_TARGETS + 1),
    };

    expect_eq(protocol::serialize(oversized_multi, buffer), static_cast<size_t>(0),
        "command serializer should reject oversized multi_targets_count");
}

void test_command_rejects_invalid_wire_multi_count() {
    constexpr std::array<uint8_t, 14> wire = {
        protocol::PROTOCOL_VERSION,
        static_cast<uint8_t>(protocol::PacketType::Command),
        static_cast<uint8_t>(protocol::TargetType::Multi),
        static_cast<uint8_t>(protocol::CommandType::Ping),
        0x01, 0x00, 0x00, 0x00, // command_id
        0x02, 0x00, 0x00, 0x00, // timestamp
        0x04,                   // multi_targets_count > MAX_MULTI_TARGETS
        0x00,                   // payload_len
    };

    protocol::CommandPacket output{};
    expect(!protocol::deserialize(wire, output), "command deserializer should reject invalid multi target count");
}

void test_telemetry_round_trip_with_optional_fields() {
    protocol::TelemetryPacket input{
        .drone_id = protocol::DroneId::from_string("AE-09"),
        .timestamp = 0x01020304,
        .fc_connected = true,
        .radio_connected = false,
        .mode = 6,
        .optional_mask = static_cast<uint16_t>(
            protocol::TelemField_Battery |
            protocol::TelemField_GpsFix |
            protocol::TelemField_Lat |
            protocol::TelemField_Lon
        ),
        .battery_voltage = 15.7f,
        .gps_fix = 3,
        .lat = 334455667,
        .lon = -112233445,
    };

    std::array<uint8_t, protocol::MAX_RADIO_PAYLOAD> buffer{};
    const auto bytes = protocol::serialize(input, buffer);
    expect(bytes > 0, "telemetry packet should serialize");
    expect(bytes <= protocol::MAX_RADIO_PAYLOAD, "telemetry packet should fit radio payload");

    protocol::TelemetryPacket output{};
    expect(protocol::deserialize(std::span(buffer.data(), bytes), output), "telemetry packet should deserialize");
    expect_eq(output.drone_id, input.drone_id, "telemetry drone id should round-trip");
    expect_eq(output.timestamp, input.timestamp, "telemetry timestamp should round-trip");
    expect_eq(output.fc_connected, input.fc_connected, "telemetry fc_connected should round-trip");
    expect_eq(output.radio_connected, input.radio_connected, "telemetry radio_connected should round-trip");
    expect_eq(output.mode, input.mode, "telemetry mode should round-trip");
    expect_eq(output.optional_mask, input.optional_mask, "telemetry optional mask should round-trip");
    expect_float_eq(output.battery_voltage, input.battery_voltage, "telemetry battery should round-trip");
    expect_eq(output.gps_fix, input.gps_fix, "telemetry gps_fix should round-trip");
    expect_eq(output.lat, input.lat, "telemetry lat should round-trip");
    expect_eq(output.lon, input.lon, "telemetry lon should round-trip");
}

void test_telemetry_fails_when_buffer_is_too_small() {
    protocol::TelemetryPacket input{
        .drone_id = protocol::DroneId::from_string("AE-10"),
        .fc_connected = true,
        .radio_connected = true,
        .optional_mask = static_cast<uint16_t>(protocol::TelemField_Battery | protocol::TelemField_Lat),
        .battery_voltage = 16.2f,
        .lat = 99887766,
    };

    std::array<uint8_t, 8> buffer{};
    expect_eq(protocol::serialize(input, buffer), static_cast<size_t>(0),
        "telemetry serializer should fail on undersized buffer");
}

void test_telemetry_rejects_overflowing_optional_set() {
    protocol::TelemetryPacket input{
        .drone_id = protocol::DroneId::from_string("AE-12"),
        .timestamp = 77,
        .fc_connected = true,
        .radio_connected = true,
        .mode = 9,
        .optional_mask = static_cast<uint16_t>(
            protocol::TelemField_Battery |
            protocol::TelemField_GpsFix |
            protocol::TelemField_Lat |
            protocol::TelemField_Lon |
            protocol::TelemField_Alt |
            protocol::TelemField_Yaw |
            protocol::TelemField_MissionState
        ),
        .battery_voltage = 14.9f,
        .gps_fix = 4,
        .lat = 11223344,
        .lon = -55667788,
        .alt = 765432,
        .yaw = 1800,
        .mission_state = 2,
    };

    std::array<uint8_t, protocol::MAX_RADIO_PAYLOAD> buffer{};
    expect_eq(protocol::serialize(input, buffer), static_cast<size_t>(0),
        "telemetry serializer should reject payloads that exceed one radio frame");
}

void test_event_round_trip() {
    protocol::EventPacket input{
        .drone_id = protocol::DroneId::from_string("AE-07"),
        .command_id = 404,
        .command_type = protocol::CommandType::Rtl,
        .status = protocol::EventStatus::Failed,
        .timestamp = 424242,
        .reason = protocol::FailureReason::NoFcConnection,
    };

    std::array<uint8_t, protocol::MAX_RADIO_PAYLOAD> buffer{};
    const auto bytes = protocol::serialize(input, buffer);
    expect(bytes > 0, "event packet should serialize");

    protocol::EventPacket output{};
    expect(protocol::deserialize(std::span(buffer.data(), bytes), output), "event packet should deserialize");
    expect_eq(output.drone_id, input.drone_id, "event drone id should round-trip");
    expect_eq(output.command_id, input.command_id, "event command_id should round-trip");
    expect_eq(output.command_type, input.command_type, "event command_type should round-trip");
    expect_eq(output.status, input.status, "event status should round-trip");
    expect_eq(output.timestamp, input.timestamp, "event timestamp should round-trip");
    expect_eq(output.reason, input.reason, "event reason should round-trip");
}

void test_rejects_wrong_packet_type() {
    protocol::EventPacket event{
        .drone_id = protocol::DroneId::from_string("AE-11"),
        .command_id = 5,
        .command_type = protocol::CommandType::Ping,
        .status = protocol::EventStatus::Accepted,
        .timestamp = 9,
        .reason = protocol::FailureReason::None,
    };

    std::array<uint8_t, protocol::MAX_RADIO_PAYLOAD> buffer{};
    const auto bytes = protocol::serialize(event, buffer);
    expect(bytes > 0, "event packet should serialize for wrong-type test");

    protocol::TelemetryPacket telemetry{};
    expect(!protocol::deserialize(std::span(buffer.data(), bytes), telemetry),
        "telemetry deserializer should reject event packet");
}

} // namespace

int main() {
    test_drone_and_group_id_views();
    test_command_round_trip_drone_target();
    test_command_round_trip_multi_target();
    test_command_rejects_invalid_lengths();
    test_command_rejects_invalid_wire_multi_count();
    test_telemetry_round_trip_with_optional_fields();
    test_telemetry_fails_when_buffer_is_too_small();
    test_telemetry_rejects_overflowing_optional_set();
    test_event_round_trip();
    test_rejects_wrong_packet_type();

    std::cout << "protocol_serializer_test: OK\n";
    return 0;
}
