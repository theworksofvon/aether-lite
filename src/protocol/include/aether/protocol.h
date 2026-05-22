#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    AETHER_PROTOCOL_VERSION  = 1,
    AETHER_MAX_RADIO_PAYLOAD = 32,
    AETHER_DRONE_ID_LEN      = 8,
    AETHER_GROUP_ID_LEN      = 8,
    AETHER_MAX_MULTI_TARGETS = 3,
    AETHER_MAX_CMD_PAYLOAD   = 8,
};

typedef enum {
    AETHER_PKT_COMMAND   = 1,
    AETHER_PKT_TELEMETRY = 2,
    AETHER_PKT_EVENT     = 3,
} aether_packet_type_t;

typedef enum {
    AETHER_TARGET_DRONE     = 1,
    AETHER_TARGET_GROUP     = 2,
    AETHER_TARGET_BROADCAST = 3,
    AETHER_TARGET_MULTI     = 4,
} aether_target_type_t;

typedef enum {
    AETHER_CMD_PING          = 1,
    AETHER_CMD_HEALTH_CHECK  = 2,
    AETHER_CMD_SET_MODE      = 3,
    AETHER_CMD_HOLD          = 4,
    AETHER_CMD_RTL           = 5,
    AETHER_CMD_ARM           = 6,
    AETHER_CMD_DISARM        = 7,
    AETHER_CMD_TAKEOFF       = 8,
    AETHER_CMD_LAND          = 9,
    AETHER_CMD_GOTO_WAYPOINT = 10,
} aether_command_type_t;

typedef enum {
    AETHER_EVENT_ACCEPTED  = 1,
    AETHER_EVENT_FAILED    = 2,
    AETHER_EVENT_COMPLETED = 3,
} aether_event_status_t;

typedef enum {
    AETHER_FAIL_NONE             = 0,
    AETHER_FAIL_NO_FC_CONNECTION = 1,
    AETHER_FAIL_UNSUPPORTED      = 2,
    AETHER_FAIL_INVALID_COMMAND  = 3,
    AETHER_FAIL_TIMEOUT          = 4,
} aether_failure_reason_t;

typedef struct {
    uint8_t bytes[AETHER_DRONE_ID_LEN];
} aether_drone_id_t;

typedef struct {
    uint8_t bytes[AETHER_GROUP_ID_LEN];
} aether_group_id_t;

enum {
    AETHER_TELEM_FIELD_BATTERY       = 1u << 0,
    AETHER_TELEM_FIELD_GPS_FIX       = 1u << 1,
    AETHER_TELEM_FIELD_LAT           = 1u << 2,
    AETHER_TELEM_FIELD_LON           = 1u << 3,
    AETHER_TELEM_FIELD_ALT           = 1u << 4,
    AETHER_TELEM_FIELD_YAW           = 1u << 5,
    AETHER_TELEM_FIELD_MISSION_STATE = 1u << 6,
};

typedef struct {
    uint8_t               protocol_version;
    uint32_t              command_id;
    uint32_t              timestamp;
    aether_target_type_t  target_type;
    aether_command_type_t command_type;
    aether_drone_id_t     drone_target;
    aether_group_id_t     group_target;
    aether_drone_id_t     multi_targets[AETHER_MAX_MULTI_TARGETS];
    uint8_t               multi_targets_count;
    uint8_t               payload[AETHER_MAX_CMD_PAYLOAD];
    uint8_t               payload_len;
} aether_command_packet_t;

typedef struct {
    uint8_t           protocol_version;
    aether_drone_id_t drone_id;
    uint32_t          timestamp;
    bool              fc_connected;
    bool              radio_connected;
    uint8_t           mode;
    uint16_t          optional_mask;
    float             battery_voltage;
    uint8_t           gps_fix;
    int32_t           lat;
    int32_t           lon;
    int32_t           alt;
    int16_t           yaw;
    uint8_t           mission_state;
} aether_telemetry_packet_t;

typedef struct {
    uint8_t                 protocol_version;
    aether_drone_id_t       drone_id;
    uint32_t                command_id;
    aether_command_type_t   command_type;
    aether_event_status_t   status;
    uint32_t                timestamp;
    aether_failure_reason_t reason;
} aether_event_packet_t;

void aether_protocol_init(void);

aether_drone_id_t aether_drone_id_from_string(const char *s);
aether_group_id_t aether_group_id_from_string(const char *s);
bool              aether_drone_id_eq(aether_drone_id_t a, aether_drone_id_t b);
bool              aether_group_id_eq(aether_group_id_t a, aether_group_id_t b);

bool aether_protocol_peek_packet_type(const uint8_t *buf, size_t len,
                                      aether_packet_type_t *out);

bool aether_protocol_serialize_command(const aether_command_packet_t *pkt,
                                       uint8_t *buf, size_t buf_len,
                                       size_t *out_len);
bool aether_protocol_serialize_telemetry(const aether_telemetry_packet_t *pkt,
                                         uint8_t *buf, size_t buf_len,
                                         size_t *out_len);
bool aether_protocol_serialize_event(const aether_event_packet_t *pkt,
                                     uint8_t *buf, size_t buf_len,
                                     size_t *out_len);

bool aether_protocol_deserialize_command(const uint8_t *buf, size_t len,
                                         aether_command_packet_t *out);
bool aether_protocol_deserialize_telemetry(const uint8_t *buf, size_t len,
                                           aether_telemetry_packet_t *out);
bool aether_protocol_deserialize_event(const uint8_t *buf, size_t len,
                                       aether_event_packet_t *out);
