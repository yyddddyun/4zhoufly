#include "remote.h"
#include "config.h"
#include "pid_tuning.h"
#include <math.h>

enum { CENTER_MS = 200, HOLD_MS = 2000, TIMEOUT_MS = RX_TIMEOUT_US / 1000u };
static const Sticks neutral = {50,50,50,50};

void remote_init(Remote *rc)
{
    *rc = (Remote){.sticks = neutral, .heading.w = 1.f,
                   .target = {.q.w = 1.f, .stationary_bench = true}};
}

static float axis(unsigned raw, unsigned deadband)
{
    int d = (int)raw - 50;
    int mag = d < 0 ? -d : d;
    if (mag <= (int)deadband) return 0.f;
    float f = (float)(mag - (int)deadband) / (float)(50u - deadband);
    return d < 0 ? -f : f;
}

float remote_lift(const Remote *rc)
{
    return axis(rc->sticks.lift, 5);
}

static bool centered(Sticks s)
{
    return !axis(s.lift,5) && !axis(s.yaw,5) && !axis(s.pitch,5) && !axis(s.roll,5);
}

static void lock(Remote *rc)
{
    if (rc->safety != RC_ESTOP) rc->safety = RC_LOCKED;
    rc->released = false;
    rc->pressing = false;
    rc->new_frame = false;
}

void remote_disarm(Remote *rc, Pipeline *p)
{
    lock(rc);
    rc->tracking_height = false;
    rc->target = (Setpoint){.q.w=1.f,.stationary_bench=true};
    cascade_reset(&p->pid);
    p->output = (ControlOut){0};
}

static void expire(Remote *rc, uint32_t now)
{
    if ((rc->state == RC_ACTIVE || rc->state == RC_CENTER) &&
        now - rc->last_ms >= TIMEOUT_MS) {
        rc->state = RC_LOST;
        rc->centering = false;
        rc->sticks = neutral;
        rc->keys = 0;
        lock(rc);
    }
}

bool remote_receive(Remote *rc, const uint8_t *b, uint32_t n, uint32_t now)
{
    expire(rc,now);
    if (!b || n != RC_PACKET_BYTES || b[0] != RC_BODY_BYTES ||
        b[1] != 0xaa || b[9] != 0xff) {
        // A bad packet is not a stop command. It cannot refresh the link.
        if (!MANUAL_THROTTLE || rc->safety != RC_ARMED) lock(rc);
        ++rc->rejected;
        return false;
    }
    // Stops take precedence even with invalid sticks or a repeated sequence.
    uint8_t keys = b[6];
    if (keys & KEY_ESTOP) rc->safety = RC_ESTOP;
    if (keys & (KEY_STOP | KEY_ESTOP)) lock(rc);
    Sticks s = {b[2],b[3],b[4],b[5]};
    uint16_t seq = b[7] | ((uint16_t)b[8] << 8);
    uint16_t delta = seq - rc->sequence;
    if (!rc_sticks_valid(s) || (keys & ~KEY_MASK)) {
        // A bad packet is not a stop command. It cannot refresh the link.
        if (!MANUAL_THROTTLE || rc->safety != RC_ARMED) lock(rc);
        ++rc->rejected;
        return false;
    }
    if ((rc->state == RC_ACTIVE || rc->state == RC_CENTER) &&
        (!delta || delta >= 0x8000u)) {
        ++rc->rejected;
        return false;
    }
    // A long gap during a hold can hide a release. Do not count that gap
    // towards arming, even if the link itself has not yet timed out.
    if (rc->pressing && now - rc->last_ms > 80u) lock(rc);
    rc->sequence = seq;
    rc->keys = keys;
    rc->new_frame = true;
    rc->sticks = s;
    rc->last_ms = now;
    ++rc->valid;
    if (rc->state != RC_ACTIVE) {
        rc->state = RC_CENTER;
        if (!centered(s)) {
            rc->centering = false;
        } else if (!rc->centering) {
            rc->centering = true;
            rc->centered_since = now;
        } else if (now - rc->centered_since >= CENTER_MS) {
            rc->state = RC_ACTIVE; // link only, not permission to run PID
        }
    }
    return true;
}

// Swing/twist decomposition around world Z, not an Euler conversion.
static Quat heading_of(Quat q)
{
    float n2 = q.w*q.w + q.z*q.z;
    if (n2 < 1.e-6f) return (Quat){.w=1.f};
    float k = 1.f/sqrtf(n2);
    return (Quat){.w=q.w*k, .z=q.z*k};
}

void remote_rotation(Remote *rc, const Pipeline *p, float dt, float authority)
{
    if (rc->safety != RC_ARMED) return;
    if (authority <= 0.f) {
        if (MANUAL_THROTTLE) rc->heading=heading_of(p->attitude.q);
        rc->target.q = rc->heading;
        return;
    }
    // High stick turns right in FLU. Quaternion increment uses half the angle.
    const float full_dps = MANUAL_THROTTLE ? yaw_stick_dps : 60.f;
    float a = -(full_dps * (3.14159265f / 360.f)) * axis(rc->sticks.yaw,5) * dt * authority;
    rc->target.freeze_yaw_i = a != 0.f;
    Quat h = rc->heading;
    if (a != 0.f)
        h = heading_of((Quat){.w=h.w - a*h.z, .z=h.z + a*h.w});
    if (MANUAL_THROTTLE) {
        // Bound the heading sent to the controller this tick, not the
        // centered-stick reference. Use the shortest quaternion arc.
        Quat m=heading_of(p->attitude.q);
        float dot=m.w*h.w + m.z*h.z;
        float cross=m.w*h.z - m.z*h.w;
        if (fabsf(dot)<.991444861f) {
            rc->target.freeze_yaw_i = true; // do not learn the 15-degree heading clamp as trim
            float z=(dot<0.f ? -cross : cross)<0.f ? -.130526192f : .130526192f;
            h=(Quat){.w=.991444861f*m.w-z*m.z, .z=.991444861f*m.z+z*m.w};
        }
    }
    // Only a pilot turn may change the stored heading in flight. Store the
    // bounded command then, so a held stick cannot queue a large turn.
    if (a != 0.f) rc->heading = h;

    // One horizontal rotation vector, not two independent angle limits.
    // Manual flight: sin(30 deg / 2); other profiles use 20 degrees.
    float x = axis(rc->sticks.roll,5), y = axis(rc->sticks.pitch,5);
    float r2 = x*x + y*y;
    float k = MANUAL_THROTTLE && authority==1.f ? .258819045f : .173648178f * authority;
    if (r2 > 1.f) k /= sqrtf(r2);
    x *= k;
    y *= k;
    float w = sqrtf(1.f-x*x-y*y);
    rc->target.q = (Quat){h.w*w, h.w*x-h.z*y, h.w*y+h.z*x, h.z*w};
}

// An unavailable barometer disables vertical feedback in manual flight.
// It must not interrupt attitude stabilization or the pilot's throttle.
static bool feedback_ok(const Pipeline *p)
{
    return p->attitude_valid && p->control_valid && (MANUAL_THROTTLE || p->height_valid);
}

static void update_safety(Remote *rc, const Pipeline *p)
{
    if (rc->state != RC_ACTIVE || !feedback_ok(p) || (rc->keys & (KEY_STOP | KEY_ESTOP))) {
        lock(rc);
        return;
    }
    if (rc->safety == RC_ESTOP || rc->safety == RC_ARMED) return;
    // Require near-level attitude and centered sticks throughout the hold.
    if (!centered(rc->sticks) || !(p->attitude.R[2][2] >= .966f)) {
        lock(rc);
        return;
    }
    if (!rc->new_frame) return;
    if (!rc->keys) {
        // Manual: finish only on a new centered release frame. No PWM while held.
        if (MANUAL_THROTTLE && rc->pressing && rc->last_ms - rc->press_ms >= HOLD_MS)
            rc->safety = RC_ARMED;
        rc->pressing = false;
        rc->released = true;
    } else if (rc->keys == KEY_ARM && rc->released) {
        rc->pressing = true;
        rc->press_ms = rc->last_ms;
        rc->released = false;
    } else if (!MANUAL_THROTTLE && rc->pressing && rc->last_ms - rc->press_ms >= HOLD_MS) {
        rc->pressing = false;
        rc->safety = RC_ARMED;
    }
}

// Run after estimation too: a fault on this tick must suppress that tick's
// calculation, and locked bench time must never build up PID integrals.
void remote_guard(Remote *rc, Pipeline *p)
{
    // The 50-degree in-flight cutoff applies only to non-manual builds.
    if (rc->state != RC_ACTIVE || !feedback_ok(p) ||
        (!MANUAL_THROTTLE && !(p->attitude.R[2][2] >= .64278761f)))
        lock(rc);
    if (rc->pressing && !(p->attitude.R[2][2] >= .966f)) lock(rc);
    if (rc->safety != RC_ARMED) {
        cascade_reset(&p->pid);
        p->output = (ControlOut){0};
    }
}

void remote_update(Remote *rc, Pipeline *p, uint32_t now, float dt)
{
    expire(rc,now);
    if (!p->attitude_valid || !(dt > 0.f && dt <= .020f)) {
        if (rc->state == RC_ACTIVE) rc->state = RC_LOST;
        rc->centering = false;
    }
    update_safety(rc, p);
    rc->new_frame = false;
    if (rc->safety != RC_ARMED) {
        // Drop the old demand immediately; never reuse it after reconnect.
        if (!rc->target.stationary_bench) cascade_reset(&p->pid);
        rc->tracking_height = false;
        rc->target = (Setpoint){.q.w=1.f, .stationary_bench=true};
        if (rc->state != RC_WAIT) {
            if (p->attitude_valid) rc->target.q = heading_of(p->attitude.q);
            if (p->height_valid) rc->target.height_m = p->vertical.z;
        }
        return;
    }
    if (rc->target.stationary_bench) {
        cascade_reset(&p->pid);
        rc->heading = heading_of(p->attitude.q);
        rc->target.stationary_bench = false;
    }
    // Manual lift and height references are owned exclusively by drive.c.
    if (MANUAL_THROTTLE) return;
    float lift = remote_lift(rc);
    if (!rc->tracking_height) {
        rc->target.height_m = p->vertical.z;
        rc->tracking_height = lift == 0.f;
    } else if (lift!=0.f) {
        // Up to 1 m/s. Hold the requested height when the stick centers.
        float next = rc->target.height_m + lift*dt;
        float error = next - p->vertical.z;
        if (error > 2.f) next = p->vertical.z + 2.f;
        if (error < -2.f) next = p->vertical.z - 2.f;
        rc->target.height_m = next;
    }
}

Setpoint remote_step(Remote *rc, Pipeline *p, uint32_t now, float dt)
{
    remote_update(rc,p,now,dt);
    remote_rotation(rc,p,dt,1.f);
    return rc->target;
}
