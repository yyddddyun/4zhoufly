#include "cascade.h"
#include <math.h>

#include "pid_tuning.h"

// IMU and telemetry remain in deg/s. Only the yaw rate gains act on rad/s;
// convert both inputs before the PID, including integration and D on measurement.
static const float yaw_rad_per_deg = 0.01745329252f;

static float limit(float v, float bound)
{
    return v > bound ? bound : (v < -bound ? -bound : v);
}

// ARMClang's default finite-math mode can optimize isfinite() away.
// Check the binary32 exponent directly before doing any arithmetic.
static bool finite_float(float value)
{
    volatile union { float f; uint32_t bits; } v = {.f = value};
    return (v.bits & 0x7f800000u) != 0x7f800000u;
}

static bool normalize(Quat *q)
{
    if (!finite_float(q->w) || !finite_float(q->x) ||
        !finite_float(q->y) || !finite_float(q->z)) return false;
    float n2 = q->w*q->w + q->x*q->x + q->y*q->y + q->z*q->z;
    if (!finite_float(n2) || n2 < 1e-6f) return false;
    float k = 1.f / sqrtf(n2);
    q->w *= k;
    q->x *= k;
    q->y *= k;
    q->z *= k;
    return true;
}

static Vec body_rate_sp(Quat q, Quat t, float rp_p, float heading_p)
{
    // conj(q) * target: the correction is applied on the right, in body axes.
    float w = q.w*t.w + q.x*t.x + q.y*t.y + q.z*t.z;
    float x = q.w*t.x - q.x*t.w - q.y*t.z + q.z*t.y;
    float y = q.w*t.y - q.y*t.w - q.z*t.x + q.x*t.z;
    float z = q.w*t.z - q.z*t.w - q.x*t.y + q.y*t.x;

    // PX4-style error 2*imag(canonical(q_error)). At exactly half a turn
    // choose the first nonzero axis component positive, even for -q.
    float first = x != 0.f ? x : (y != 0.f ? y : z);
    bool flip = w < 0.f || (w == 0.f && first < 0.f);
    const float k_rp = 2.f * rp_p * 57.2957795f;
    x *= k_rp;
    y *= k_rp;
    z *= 2.f * heading_p * 57.2957795f;

    // Limit the rate vector after applying the independent outer gains.
    const float max_rate = 240.f;
    float n2 = x*x + y*y + z*z;
    float scale = n2 > max_rate*max_rate ? max_rate / sqrtf(n2) : 1.f;
    if (flip) scale = -scale;
    return (Vec){scale*x, scale*y, scale*z};
}

static float pid_demand(CascadePID *s, const Gains *g, float sp, float value, float dt)
{
    // Low-pass the measurement slope, not the setpoint step. Combining
    // the filter with differencing avoids dividing by a small dt.
    if (s->initialized) {
        s->derivative = (g->tau_s * s->derivative + (value - s->previous))
                        / (g->tau_s + dt);
    }
    s->previous = value;
    s->initialized = true;

    float error = sp - value;
    float pd = g->kp * error - g->kd * s->derivative;
    float next_i = limit(s->integral + g->ki * error * dt, g->i_limit);
    // Reject integration further into saturation, but allow unwinding.
    if (!((pd + next_i > 1.f && error > 0.f) ||
          (pd + next_i < -1.f && error < 0.f))) {
        s->integral = next_i;
    }
    return pd + s->integral;
}

static float pid_step(CascadePID *s, const Gains *g, float sp, float value, float dt)
{
    return limit(pid_demand(s, g, sp, value, dt), 1.f);
}

void cascade_reset(Cascade *s)
{
    if (s) *s = (Cascade){0};
}

bool cascade_control(Cascade *s, Quat q, Vec gyro_dps, float z, float vz,
                     const Setpoint *sp_target, bool height_valid, float dt_s, ControlOut *out)
{
    if (out) *out = (ControlOut){0};
    if (!sp_target) {
        cascade_reset(s);
        return false;
    }
    Quat target = sp_target->q;
    float z_target = sp_target->height_m, climb = sp_target->climb_mps;
    bool vertical = height_valid && !sp_target->manual_collective;
    if (!s || !out || !finite_float(dt_s) || dt_s <= 0.f || dt_s > 0.05f ||
        !finite_float(gyro_dps.x) || !finite_float(gyro_dps.y) || !finite_float(gyro_dps.z) ||
        !normalize(&q) || !normalize(&target) ||
        (vertical && (!finite_float(z) || !finite_float(vz) ||
                      !finite_float(z_target) || !finite_float(climb)))) {
        cascade_reset(s);
        return false;
    }

    Vec sp = body_rate_sp(q, target, attitude_p, yaw_p);
    out->rate_sp_dps = sp;
    // Keep the roll/pitch direction into the mixer. Independent clipping
    // would turn e.g. a 5:1 correction into 1:1 before PWM allocation.
    float r = pid_demand(&s->x, &roll_pid, sp.x, gyro_dps.x, dt_s);
    float p = pid_demand(&s->y, &pitch_pid, sp.y, gyro_dps.y, dt_s);
    float peak = fmaxf(fabsf(r), fabsf(p));
    if (peak > 1.f) {
        r /= peak;
        p /= peak;
    }
    out->torque.x = r;
    out->torque.y = p;
    Gains yaw = yaw_pid;
    if (sp_target->freeze_yaw_i) yaw.ki = 0.f;
    out->torque.z = pid_step(&s->z, &yaw, sp.z * yaw_rad_per_deg,
                            gyro_dps.z * yaw_rad_per_deg, dt_s);
    if (vertical) {
        // Stick: command vertical speed directly. Center: hold captured height.
        out->vz_sp = limit(climb != 0.f ? climb : height_p * (z_target - z), 2.f);
        Gains vz_gains = vz_pid;
        if (sp_target->freeze_vz_i) vz_gains.ki = 0.f;
        out->thrust_delta = pid_step(&s->vertical, &vz_gains, out->vz_sp, vz, dt_s);
    } else {
        s->vertical = (CascadePID){0};
    }

    // Even finite measurements can overflow when differenced.
    if (!finite_float(s->x.derivative) || !finite_float(s->y.derivative) ||
        !finite_float(s->z.derivative) || !finite_float(s->vertical.derivative)) {
        cascade_reset(s);
        *out = (ControlOut){0};
        return false;
    }
    return true;
}

#if TOYFC_PID_CAPTURE
#include "config.h"
#include "pid_capture.h"
#include "main.h"
#if ENABLE_MOTORS || !TOYFC_BENCH
#error "PID scope requires a motor-disabled bench"
#endif

// ST-Link writes only the 8-word request; token is written last. The
// independent PID state cannot feed back into the controller or motors.
typedef struct {
    uint32_t axis;
    float outer;
    Gains gains;
    uint32_t token;
} ScopeRequest;
typedef struct {
    uint32_t us;
    float sp, measured, error, p, i, d, output;
} ScopeRow;
typedef struct {
    uint32_t magic, ack, state, count;
    ScopeRequest request;
    ScopeRow rows[400];
} PidScope;
_Static_assert(sizeof(PidScope)==12848, "PID scope SWD ABI");
volatile PidScope g_pid_scope;

static bool bounded(float x, float hi)
{
    return finite_float(x) && x>=0.f && x<=hi;
}

void pid_capture_tick(const Pipeline *p, Vec gyro, uint32_t dt_us, bool permitted)
{
    static CascadePID shadow;
    static ScopeRequest r;
    static Quat target;
    static float height;
    static uint32_t us;
    volatile PidScope *s=&g_pid_scope;
    s->magic=0x50494431u;
    uint32_t token=s->request.token;
    if (token && token!=s->ack) {
        __DMB();
        r=s->request;
        if (token!=r.token) return;
        s->state=1;
        s->count=0;
        s->ack=token;
        if (r.axis>3 || !bounded(r.outer,20.f) || !bounded(r.gains.kp,5.f) ||
            !bounded(r.gains.ki,5.f) || !bounded(r.gains.kd,1.f) ||
            !bounded(r.gains.tau_s,1.f) || !bounded(r.gains.i_limit,1.f)) {
            s->state=3;
            return;
        }
        target=p->attitude.q;
        height=p->vertical.z;
        shadow=(CascadePID){0};
        us=0;
    }
    if (s->state!=1) return;
    unsigned n=s->count;
    if (!permitted || !p->attitude_valid || !p->control_valid || !dt_us ||
        dt_us>12000 || n>=400 || (r.axis==3 && !p->height_valid)) {
        s->state=4;
        return;
    }
    float sp, value;
    if (r.axis==3) {
        sp=limit(r.outer*(height-p->vertical.z),2.f);
        value=p->vertical.vz;
    } else {
        Vec rate=body_rate_sp(p->attitude.q, target,
                              r.axis == 2 ? attitude_p : r.outer,
                              r.axis == 2 ? r.outer : yaw_p);
        sp=r.axis==0 ? rate.x : (r.axis==1 ? rate.y : rate.z);
        value=r.axis==0 ? gyro.x : (r.axis==1 ? gyro.y : gyro.z);
    }
    float unit = r.axis == 2 ? yaw_rad_per_deg : 1.f;
    float output=pid_step(&shadow,&r.gains,sp*unit,value*unit,dt_us*1.e-6f);
    float error=sp-value;
    s->rows[n]=(ScopeRow){us,sp,value,error,r.gains.kp*error*unit,
                          shadow.integral,-r.gains.kd*shadow.derivative,output};
    us+=dt_us;
    s->count=n+1;
    __DMB();
    if (n==399) s->state=2;
}
#endif
