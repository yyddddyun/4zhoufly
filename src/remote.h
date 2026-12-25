#pragma once
#include "rc_packet.h"
#include "pipeline.h"

typedef enum { RC_WAIT, RC_CENTER, RC_ACTIVE, RC_LOST } RcState;
// Value 1 was the old HOLD state. Keep the other SWD IDs stable.
// Counting a key press is not motor permission: it happens while locked.
typedef enum { RC_LOCKED = 0, RC_ARMED = 2, RC_ESTOP = 3 } SafetyState;

typedef struct {
    RcState state;
    SafetyState safety;
    uint32_t press_ms;
    uint16_t sequence;
    uint8_t keys;
    bool released, new_frame, pressing;
    Sticks sticks;
    uint32_t last_ms, centered_since, valid, rejected;
    bool centering, tracking_height;
    Quat heading;
    Setpoint target;
} Remote;

// Shared by flight commands, recenter detection and height telemetry.
enum { STICK_DEADBAND = 5 };
static inline int stick_direction(uint8_t channel)
{
    return channel < 50 - STICK_DEADBAND ? -1 : channel > 50 + STICK_DEADBAND ? 1 : 0;
}

void remote_init(Remote *rc);
void remote_disarm(Remote *rc, Pipeline *p);
bool remote_receive(Remote *rc, const uint8_t *packet, uint32_t length, uint32_t now_ms);
// The same normalized lift is used for manual collective and climb rate.
float remote_lift(const Remote *rc);
void remote_update(Remote *rc, Pipeline *p, uint32_t now_ms, float dt);
void remote_rotation(Remote *rc, const Pipeline *p, float dt, float authority);
Setpoint remote_step(Remote *rc, Pipeline *p, uint32_t now_ms, float dt);
void remote_guard(Remote *rc, Pipeline *p);
