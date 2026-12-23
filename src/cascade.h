#pragma once
#include "attitude.h"

typedef struct {
    float integral, previous, derivative;
    bool initialized;
} CascadePID;

typedef struct {
    CascadePID x, y, z, vertical;
} Cascade;

typedef struct {
    Quat q;
    float height_m, climb_mps; // nonzero climb command bypasses the height P loop
    bool stationary_bench;
    bool manual_collective;     // bypass vertical PID during direct throttle
    bool freeze_yaw_i;          // retain learned bias without integrating a commanded turn
    bool freeze_vz_i;           // keep hover trim, don't learn commanded climbs or descents
} Setpoint;

typedef struct {
    Vec rate_sp_dps, torque;   // torque: signed roll, pitch, yaw duty increments
    float vz_sp, thrust_delta; // thrust_delta: common duty increment
} ControlOut;

// Zero-initialize or reset before first use. No shared controller state.
void cascade_reset(Cascade *s);

// FLU body rates in deg/s, world z in m and vz in m/s (up positive).
// Each PID returns a duty increment, not a speed or torque request.
bool cascade_control(Cascade *s, Quat q, Vec gyro_dps, float z, float vz,
                     const Setpoint *target, bool height_valid, float dt_s, ControlOut *out);

// Position-only interface for existing offline tests.
static inline bool cascade_step(Cascade *s, Quat q, Vec gyro_dps, float z, float vz,
                                Quat target, float z_target, bool height_valid, float dt_s,
                                ControlOut *out)
{
    Setpoint sp = {.q = target, .height_m = z_target};
    return cascade_control(s, q, gyro_dps, z, vz, &sp, height_valid, dt_s, out);
}
