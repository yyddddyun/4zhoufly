#include "control_tick.h"
#include "config.h"
#include <math.h>

_Static_assert(MOTOR_PIN_FL < 4 && MOTOR_PIN_FR < 4 && MOTOR_PIN_RR < 4 && MOTOR_PIN_RL < 4 &&
               ((1u << MOTOR_PIN_FL) | (1u << MOTOR_PIN_FR) |
                (1u << MOTOR_PIN_RR) | (1u << MOTOR_PIN_RL)) == 15u, "quad channel map");

static bool normalized(float x)
{
    union { float f; uint32_t bits; } v = {x};
    return (v.bits & 0x7fffffffu) <= 0x3f800000u; // rejects NaN/Inf too
}

bool allocate_corrections(ControlOut demand, Allocation *out)
{
    if (!out) return false;
    *out = (Allocation){0};
    Vec t = demand.torque;
    float h = demand.thrust_delta;
    if (!normalized(t.x) || !normalized(t.y) || !normalized(t.z) || !normalized(h))
        return false;
    // PWM increments: vertical PID +/- roll +/- pitch +/- yaw (body FLU).
    float *d = out->delta;
    d[MOTOR_PIN_FR] = h - t.x - t.y + t.z;  // M1
    d[MOTOR_PIN_FL] = h + t.x - t.y - t.z;  // M2
    d[MOTOR_PIN_RL] = h + t.x + t.y + t.z;  // M3
    d[MOTOR_PIN_RR] = h - t.x + t.y - t.z;  // M4
    out->scale = 1.f;
#if !MANUAL_THROTTLE
    // Legacy bench/automatic paths have no per-motor duty clipping here.
    float peak = 1.f;
    for (unsigned i=0; i<4; ++i)
        if (fabsf(d[i]) > peak) peak = fabsf(d[i]);
    out->scale = 1.f / peak;
    if (peak > 1.f)
        for (unsigned i=0; i<4; ++i) d[i] *= out->scale;
#endif
    return true;
}

Allocation control_output(Remote *rc, Pipeline *p)
{
    remote_guard(rc, p);
    Allocation result = {0};
    if (rc->safety == RC_ARMED && !allocate_corrections(p->output, &result)) {
        p->control_valid = false;
        remote_guard(rc, p);
    }
    return result;
}

#if !MANUAL_THROTTLE
static void inhibit_windup(CascadePID *axis, float before, float requested)
{
    // Reject only integration in the direction of the unallocated demand.
    // Keep derivative history and allow the integrator to unwind.
    if ((axis->integral - before) * requested > 0.f) axis->integral = before;
}

Allocation control_tick(Remote *rc, Pipeline *p, uint32_t now_ms, float dt,
                        const Sample *imu, bool fresh, float pressure_pa)
{
    Setpoint target = remote_step(rc, p, now_ms, dt);
    return control_apply(rc,p,dt,imu,fresh,pressure_pa,target);
}

Allocation control_apply(Remote *rc, Pipeline *p, float dt, const Sample *imu,
                         bool fresh, float pressure_pa, Setpoint target)
{
    Cascade *pid = &p->pid;
    Vec previous = {pid->x.integral, pid->y.integral, pid->z.integral};
    float vertical = pid->vertical.integral;
    pipeline_step(p, imu, dt, fresh, pressure_pa, target);
    Allocation result = control_output(rc, p);
    if (result.scale > 0.f && result.scale < 1.f) {
        Vec t = p->output.torque;
        inhibit_windup(&pid->x, previous.x, t.x);
        inhibit_windup(&pid->y, previous.y, t.y);
        inhibit_windup(&pid->z, previous.z, t.z);
        inhibit_windup(&pid->vertical, vertical, p->output.thrust_delta);
    }
    return result;
}
#endif
