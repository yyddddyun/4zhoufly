#pragma once
#include "remote.h"

// M1..M4 increments before adding base duty. Sums may exceed +/-1 before clipping.
typedef struct {
    float delta[4];
    float scale;  // Manual: R/P/Y fraction after PWM rail limiting. H is separate.
} Allocation;

bool allocate_corrections(ControlOut demand, Allocation *out);
Allocation control_output(Remote *rc, Pipeline *p);

// Legacy automatic and bench entry points.
Allocation control_apply(Remote *rc, Pipeline *p, float dt, const Sample *imu,
                         bool fresh, float pressure_pa, Setpoint target);

Allocation control_tick(Remote *rc, Pipeline *p, uint32_t now_ms, float dt,
                        const Sample *imu, bool fresh, float pressure_pa);
