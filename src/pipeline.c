#include "pipeline.h"

void pipeline_reset(Pipeline *s)
{
    *s = (Pipeline){0};
    attitude_reset(&s->attitude);
}

// Only while sitting on the bench before first movement. A slow ambient
// pressure change would otherwise drive the simulated thrust to a limit.
// Never follow a new pressure plateau after the board has been lifted.
static void update_datum(Pipeline *s, Sample imu, bool allowed)
{
    if (s->datum_frozen) return;
    Vertical *v = &s->vertical;
    Vec a = imu.a, g = imu.g;
    float a2 = a.x*a.x + a.y*a.y + a.z*a.z;
    float w2 = g.x*g.x + g.y*g.y + g.z*g.z;
    if (!allowed || w2 > 0.36f || a2 < 0.966f || a2 > 1.034f ||
        (v->p0 && (!s->height_valid || v->z*v->z > 0.0225f || v->vz*v->vz > 0.0225f))) {
        s->datum_frozen = true;
    }
}

void pipeline_estimate(Pipeline *s, const Sample *imu, float dt_s,
                       bool fresh, float pressure_pa, bool stationary)
{
    if (!imu || !attitude_step(&s->attitude, *imu, dt_s)) {
        // No PID on stale inertial feedback. Re-align and re-acquire
        // the relative datum rather than integrating across a gap.
        pipeline_reset(s);
        s->datum_frozen = true;
        return;
    }
    s->attitude_valid = true;
    Vertical *v = &s->vertical;
    update_datum(s, *imu, stationary);
    bool have_datum = v->p0 > 0.f;
    float observation_dt = v->age + dt_s;
    s->height_valid = vertical_step(v, &s->attitude, imu->a, dt_s, fresh, pressure_pa);
    if (!s->datum_frozen) {
        // Keep the desk zero's ~1 s time constant independent of sample rate.
        // Carry the rounding remainder: at 200 Hz dp*dt can be below one ULP.
        float dp = pressure_pa - v->p0;
        if (have_datum && fresh && s->height_valid && v->age == 0.f && dp*dp < 16.f) {
            float gain = observation_dt < 0.0625f ? observation_dt : 0.0625f;
            float old = v->p0;
            s->datum_residual_pa += dp * gain;
            v->p0 += s->datum_residual_pa;
            s->datum_residual_pa -= v->p0 - old;
        }
        // No actuators can remove a standing error on the desk. Retain
        // derivative history, but do not wind up the integrators at rest.
        s->pid.x.integral = s->pid.y.integral = 0.f;
        s->pid.z.integral = s->pid.vertical.integral = 0.f;
    }
}

void pipeline_control(Pipeline *s, const Sample *imu, float dt_s, const Setpoint *target)
{
    s->control_valid = s->attitude_valid && imu &&
        cascade_control(&s->pid, s->attitude.q, imu->g, s->vertical.z, s->vertical.vz,
                        target, s->height_valid, dt_s, &s->output);
}

void pipeline_step(Pipeline *s, const Sample *imu, float dt_s,
                   bool fresh, float pressure_pa, Setpoint target)
{
    pipeline_estimate(s, imu, dt_s, fresh, pressure_pa, target.stationary_bench);
    pipeline_control(s, imu, dt_s, &target);
}
