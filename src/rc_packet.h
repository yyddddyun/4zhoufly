#pragma once
#include <stdbool.h>
#include <stdint.h>

// v2: length, AA, four sticks, AUX flags, little-endian sequence, FF, padding.
// Distinct length so a v1 receiver cannot interpret a stop as a stick command.
enum { RC_BODY_BYTES = 9, RC_PACKET_BYTES = 32 };
enum { KEY_ARM = 1, KEY_STOP = 2, KEY_ESTOP = 4 | 8, KEY_MASK = 15 };
typedef struct { uint8_t lift, yaw, pitch, roll; } Sticks;

static inline bool rc_sticks_valid(Sticks s)
{
    return s.lift <= 100 && s.yaw <= 100 && s.pitch <= 100 && s.roll <= 100;
}

static inline bool rc_pack(uint8_t packet[RC_PACKET_BYTES], Sticks s, uint8_t keys, uint16_t seq)
{
    if (!packet || !rc_sticks_valid(s) || (keys & ~KEY_MASK)) return false;
    packet[0] = RC_BODY_BYTES;
    packet[1] = 0xaa;
    packet[2] = s.lift;
    packet[3] = s.yaw;
    packet[4] = s.pitch;
    packet[5] = s.roll;
    packet[6] = keys;
    packet[7] = (uint8_t)seq;
    packet[8] = (uint8_t)(seq >> 8);
    packet[9] = 0xff;
    for (unsigned i = 10; i < RC_PACKET_BYTES; ++i) packet[i] = 0;
    return true;
}
