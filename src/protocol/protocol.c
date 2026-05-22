#include "aether/protocol.h"

#include <string.h>

void aether_protocol_init(void)
{
}

aether_drone_id_t aether_drone_id_from_string(const char *s)
{
    aether_drone_id_t id = {0};
    if (s == NULL) {
        return id;
    }
    for (size_t i = 0; i < AETHER_DRONE_ID_LEN && s[i] != '\0'; i++) {
        id.bytes[i] = (uint8_t)s[i];
    }
    return id;
}

aether_group_id_t aether_group_id_from_string(const char *s)
{
    aether_group_id_t id = {0};
    if (s == NULL) {
        return id;
    }
    for (size_t i = 0; i < AETHER_GROUP_ID_LEN && s[i] != '\0'; i++) {
        id.bytes[i] = (uint8_t)s[i];
    }
    return id;
}

bool aether_drone_id_eq(aether_drone_id_t a, aether_drone_id_t b)
{
    return memcmp(a.bytes, b.bytes, AETHER_DRONE_ID_LEN) == 0;
}

bool aether_group_id_eq(aether_group_id_t a, aether_group_id_t b)
{
    return memcmp(a.bytes, b.bytes, AETHER_GROUP_ID_LEN) == 0;
}

typedef struct {
    uint8_t *buf;
    size_t   len;
    size_t   pos;
    bool     ok;
} writer_t;

typedef struct {
    const uint8_t *buf;
    size_t         len;
    size_t         pos;
    bool           ok;
} reader_t;

static void w_u8(writer_t *w, uint8_t v)
{
    if (!w->ok || w->pos + 1 > w->len) { w->ok = false; return; }
    w->buf[w->pos++] = v;
}

static void w_u16(writer_t *w, uint16_t v)
{
    if (!w->ok || w->pos + 2 > w->len) { w->ok = false; return; }
    w->buf[w->pos++] = (uint8_t)(v & 0xff);
    w->buf[w->pos++] = (uint8_t)((v >> 8) & 0xff);
}

static void w_u32(writer_t *w, uint32_t v)
{
    if (!w->ok || w->pos + 4 > w->len) { w->ok = false; return; }
    w->buf[w->pos++] = (uint8_t)(v & 0xff);
    w->buf[w->pos++] = (uint8_t)((v >> 8) & 0xff);
    w->buf[w->pos++] = (uint8_t)((v >> 16) & 0xff);
    w->buf[w->pos++] = (uint8_t)((v >> 24) & 0xff);
}

static void w_i16(writer_t *w, int16_t v) { w_u16(w, (uint16_t)v); }
static void w_i32(writer_t *w, int32_t v) { w_u32(w, (uint32_t)v); }

static void w_float(writer_t *w, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof bits);
    w_u32(w, bits);
}

static void w_bytes(writer_t *w, const uint8_t *src, size_t n)
{
    if (!w->ok || w->pos + n > w->len) { w->ok = false; return; }
    memcpy(&w->buf[w->pos], src, n);
    w->pos += n;
}

static uint8_t r_u8(reader_t *r)
{
    if (!r->ok || r->pos + 1 > r->len) { r->ok = false; return 0; }
    return r->buf[r->pos++];
}

static uint16_t r_u16(reader_t *r)
{
    if (!r->ok || r->pos + 2 > r->len) { r->ok = false; return 0; }
    uint16_t v = (uint16_t)r->buf[r->pos]
               | ((uint16_t)r->buf[r->pos + 1] << 8);
    r->pos += 2;
    return v;
}

static uint32_t r_u32(reader_t *r)
{
    if (!r->ok || r->pos + 4 > r->len) { r->ok = false; return 0; }
    uint32_t v = (uint32_t)r->buf[r->pos]
               | ((uint32_t)r->buf[r->pos + 1] << 8)
               | ((uint32_t)r->buf[r->pos + 2] << 16)
               | ((uint32_t)r->buf[r->pos + 3] << 24);
    r->pos += 4;
    return v;
}

static int16_t r_i16(reader_t *r) { return (int16_t)r_u16(r); }
static int32_t r_i32(reader_t *r) { return (int32_t)r_u32(r); }

static float r_float(reader_t *r)
{
    uint32_t bits = r_u32(r);
    float    v;
    memcpy(&v, &bits, sizeof v);
    return v;
}

static void r_bytes(reader_t *r, uint8_t *dst, size_t n)
{
    if (!r->ok || r->pos + n > r->len) { r->ok = false; return; }
    memcpy(dst, &r->buf[r->pos], n);
    r->pos += n;
}

bool aether_protocol_peek_packet_type(const uint8_t *buf, size_t len,
                                      aether_packet_type_t *out)
{
    if (buf == NULL || out == NULL || len < 1) {
        return false;
    }
    uint8_t t = buf[0];
    if (t < AETHER_PKT_COMMAND || t > AETHER_PKT_EVENT) {
        return false;
    }
    *out = (aether_packet_type_t)t;
    return true;
}

bool aether_protocol_serialize_command(const aether_command_packet_t *pkt,
                                       uint8_t *buf, size_t buf_len,
                                       size_t *out_len)
{
    if (pkt == NULL || buf == NULL || out_len == NULL) {
        return false;
    }
    if (pkt->payload_len > AETHER_MAX_CMD_PAYLOAD) {
        return false;
    }
    if (pkt->multi_targets_count > AETHER_MAX_MULTI_TARGETS) {
        return false;
    }

    writer_t w = { .buf = buf, .len = buf_len, .pos = 0, .ok = true };

    w_u8(&w, (uint8_t)AETHER_PKT_COMMAND);
    w_u8(&w, pkt->protocol_version);
    w_u32(&w, pkt->command_id);
    w_u32(&w, pkt->timestamp);
    w_u8(&w, (uint8_t)pkt->target_type);
    w_u8(&w, (uint8_t)pkt->command_type);

    switch (pkt->target_type) {
        case AETHER_TARGET_DRONE:
            w_bytes(&w, pkt->drone_target.bytes, AETHER_DRONE_ID_LEN);
            break;
        case AETHER_TARGET_GROUP:
            w_bytes(&w, pkt->group_target.bytes, AETHER_GROUP_ID_LEN);
            break;
        case AETHER_TARGET_BROADCAST:
            break;
        case AETHER_TARGET_MULTI:
            w_u8(&w, pkt->multi_targets_count);
            for (uint8_t i = 0; i < pkt->multi_targets_count; i++) {
                w_bytes(&w, pkt->multi_targets[i].bytes, AETHER_DRONE_ID_LEN);
            }
            break;
        default:
            return false;
    }

    w_u8(&w, pkt->payload_len);
    w_bytes(&w, pkt->payload, pkt->payload_len);

    if (!w.ok) {
        return false;
    }
    *out_len = w.pos;
    return true;
}

bool aether_protocol_deserialize_command(const uint8_t *buf, size_t len,
                                         aether_command_packet_t *out)
{
    if (buf == NULL || out == NULL) {
        return false;
    }
    reader_t r = { .buf = buf, .len = len, .pos = 0, .ok = true };

    uint8_t type = r_u8(&r);
    if (type != AETHER_PKT_COMMAND) {
        return false;
    }

    memset(out, 0, sizeof *out);
    out->protocol_version = r_u8(&r);
    out->command_id       = r_u32(&r);
    out->timestamp        = r_u32(&r);

    uint8_t target_type = r_u8(&r);
    if (target_type < AETHER_TARGET_DRONE || target_type > AETHER_TARGET_MULTI) {
        return false;
    }
    out->target_type  = (aether_target_type_t)target_type;
    out->command_type = (aether_command_type_t)r_u8(&r);

    switch (out->target_type) {
        case AETHER_TARGET_DRONE:
            r_bytes(&r, out->drone_target.bytes, AETHER_DRONE_ID_LEN);
            break;
        case AETHER_TARGET_GROUP:
            r_bytes(&r, out->group_target.bytes, AETHER_GROUP_ID_LEN);
            break;
        case AETHER_TARGET_BROADCAST:
            break;
        case AETHER_TARGET_MULTI: {
            uint8_t n = r_u8(&r);
            if (n > AETHER_MAX_MULTI_TARGETS) {
                return false;
            }
            out->multi_targets_count = n;
            for (uint8_t i = 0; i < n; i++) {
                r_bytes(&r, out->multi_targets[i].bytes, AETHER_DRONE_ID_LEN);
            }
            break;
        }
    }

    uint8_t payload_len = r_u8(&r);
    if (payload_len > AETHER_MAX_CMD_PAYLOAD) {
        return false;
    }
    out->payload_len = payload_len;
    r_bytes(&r, out->payload, payload_len);

    return r.ok;
}

bool aether_protocol_serialize_telemetry(const aether_telemetry_packet_t *pkt,
                                         uint8_t *buf, size_t buf_len,
                                         size_t *out_len)
{
    if (pkt == NULL || buf == NULL || out_len == NULL) {
        return false;
    }

    writer_t w = { .buf = buf, .len = buf_len, .pos = 0, .ok = true };

    w_u8(&w, (uint8_t)AETHER_PKT_TELEMETRY);
    w_u8(&w, pkt->protocol_version);
    w_bytes(&w, pkt->drone_id.bytes, AETHER_DRONE_ID_LEN);
    w_u32(&w, pkt->timestamp);

    uint8_t flags = 0;
    if (pkt->fc_connected)    flags |= 0x01;
    if (pkt->radio_connected) flags |= 0x02;
    w_u8(&w, flags);
    w_u8(&w, pkt->mode);
    w_u16(&w, pkt->optional_mask);

    if (pkt->optional_mask & AETHER_TELEM_FIELD_BATTERY) {
        w_float(&w, pkt->battery_voltage);
    }
    if (pkt->optional_mask & AETHER_TELEM_FIELD_GPS_FIX) {
        w_u8(&w, pkt->gps_fix);
    }
    if (pkt->optional_mask & AETHER_TELEM_FIELD_LAT) {
        w_i32(&w, pkt->lat);
    }
    if (pkt->optional_mask & AETHER_TELEM_FIELD_LON) {
        w_i32(&w, pkt->lon);
    }
    if (pkt->optional_mask & AETHER_TELEM_FIELD_ALT) {
        w_i32(&w, pkt->alt);
    }
    if (pkt->optional_mask & AETHER_TELEM_FIELD_YAW) {
        w_i16(&w, pkt->yaw);
    }
    if (pkt->optional_mask & AETHER_TELEM_FIELD_MISSION_STATE) {
        w_u8(&w, pkt->mission_state);
    }

    if (!w.ok) {
        return false;
    }
    *out_len = w.pos;
    return true;
}

bool aether_protocol_deserialize_telemetry(const uint8_t *buf, size_t len,
                                           aether_telemetry_packet_t *out)
{
    if (buf == NULL || out == NULL) {
        return false;
    }
    reader_t r = { .buf = buf, .len = len, .pos = 0, .ok = true };

    uint8_t type = r_u8(&r);
    if (type != AETHER_PKT_TELEMETRY) {
        return false;
    }

    memset(out, 0, sizeof *out);
    out->protocol_version = r_u8(&r);
    r_bytes(&r, out->drone_id.bytes, AETHER_DRONE_ID_LEN);
    out->timestamp = r_u32(&r);

    uint8_t flags = r_u8(&r);
    out->fc_connected    = (flags & 0x01) != 0;
    out->radio_connected = (flags & 0x02) != 0;
    out->mode            = r_u8(&r);
    out->optional_mask   = r_u16(&r);

    if (out->optional_mask & AETHER_TELEM_FIELD_BATTERY) {
        out->battery_voltage = r_float(&r);
    }
    if (out->optional_mask & AETHER_TELEM_FIELD_GPS_FIX) {
        out->gps_fix = r_u8(&r);
    }
    if (out->optional_mask & AETHER_TELEM_FIELD_LAT) {
        out->lat = r_i32(&r);
    }
    if (out->optional_mask & AETHER_TELEM_FIELD_LON) {
        out->lon = r_i32(&r);
    }
    if (out->optional_mask & AETHER_TELEM_FIELD_ALT) {
        out->alt = r_i32(&r);
    }
    if (out->optional_mask & AETHER_TELEM_FIELD_YAW) {
        out->yaw = r_i16(&r);
    }
    if (out->optional_mask & AETHER_TELEM_FIELD_MISSION_STATE) {
        out->mission_state = r_u8(&r);
    }

    return r.ok;
}

bool aether_protocol_serialize_event(const aether_event_packet_t *pkt,
                                     uint8_t *buf, size_t buf_len,
                                     size_t *out_len)
{
    if (pkt == NULL || buf == NULL || out_len == NULL) {
        return false;
    }

    writer_t w = { .buf = buf, .len = buf_len, .pos = 0, .ok = true };

    w_u8(&w, (uint8_t)AETHER_PKT_EVENT);
    w_u8(&w, pkt->protocol_version);
    w_bytes(&w, pkt->drone_id.bytes, AETHER_DRONE_ID_LEN);
    w_u32(&w, pkt->command_id);
    w_u8(&w, (uint8_t)pkt->command_type);
    w_u8(&w, (uint8_t)pkt->status);
    w_u32(&w, pkt->timestamp);
    w_u8(&w, (uint8_t)pkt->reason);

    if (!w.ok) {
        return false;
    }
    *out_len = w.pos;
    return true;
}

bool aether_protocol_deserialize_event(const uint8_t *buf, size_t len,
                                       aether_event_packet_t *out)
{
    if (buf == NULL || out == NULL) {
        return false;
    }
    reader_t r = { .buf = buf, .len = len, .pos = 0, .ok = true };

    uint8_t type = r_u8(&r);
    if (type != AETHER_PKT_EVENT) {
        return false;
    }

    memset(out, 0, sizeof *out);
    out->protocol_version = r_u8(&r);
    r_bytes(&r, out->drone_id.bytes, AETHER_DRONE_ID_LEN);
    out->command_id   = r_u32(&r);
    out->command_type = (aether_command_type_t)r_u8(&r);
    out->status       = (aether_event_status_t)r_u8(&r);
    out->timestamp    = r_u32(&r);
    out->reason       = (aether_failure_reason_t)r_u8(&r);

    return r.ok;
}
