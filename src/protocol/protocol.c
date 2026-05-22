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
