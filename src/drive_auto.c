#include "drive.h"
#include "config.h"
#include <math.h>

// Optional calibrated automatic profile only. Never linked into MANUAL_1S.
#if MANUAL_THROTTLE
#error "Use drive.c for the manual controller"
#endif

enum { FRAME_FRESH_MS = 80, BATTERY_MAX_AGE_MS = 250, LOW_CONFIRM_MS = 400 };

bool drive_profile_ok(const DriveProfile *c)
{
    return c && c->idle < c->ceiling &&
           c->idle && c->idle < c->hover && c->hover < c->ceiling &&
           c->ceiling <= 1000u && c->cutoff_mv > 0 && c->cutoff_mv < c->land_mv &&
           c->land_mv < c->arm_mv && c->arm_mv < c->max_mv && c->max_mv < 6600u;
}

void drive_stop(Drive *s, Remote *rc, Pipeline *p, uint32_t reason)
{
    *s = (Drive){.report = {.live = FW_AUTO, .reason = reason}};
    remote_disarm(rc, p); // never clears an ESTOP
}

static bool neutral(uint8_t axis)
{
    return axis >= 45 && axis <= 55;
}

static bool centered_axes(Sticks x)
{
    return neutral(x.pitch) && neutral(x.roll) && neutral(x.yaw);
}

// Count only distinct radio frames. A cached packet cannot finish a gesture.
static bool gesture(Drive *s, const Remote *rc, bool condition, uint32_t duration)
{
    if (!condition) s->holding = false;
    if (s->last_seq == rc->valid) return false;
    s->last_seq = rc->valid;
    if (rc->last_ms - s->last_frame > FRAME_FRESH_MS) s->holding = false;
    s->last_frame = rc->last_ms;
    if (!condition) return false;
    if (!s->holding) {
        s->holding = true;
        s->held_since = rc->last_ms;
    }
    return rc->last_ms - s->held_since >= duration;
}

static void enter(Drive *s, unsigned phase, uint32_t now)
{
    s->report.phase = phase;
    s->since = now;
    s->holding = false;
}

static unsigned power_check(Drive *s, const DriveProfile *c, DriveBattery b, uint32_t now)
{
    if (!drive_profile_ok(c)) return D_PROFILE;
    uint32_t mv = b.reading.mv;
    if (b.reading.status != VBAT_MEASURED || now - b.sampled_ms > BATTERY_MAX_AGE_MS) return D_VBAT;
    if (mv > c->max_mv) return D_VBAT;
    if (mv <= c->cutoff_mv || (s->report.phase <= DRIVE_WAIT && mv < c->arm_mv)) return D_LOW;
    if (mv > c->land_mv) s->low = false;
    else if (!s->low) {
        s->low = true;
        s->low_since = b.sampled_ms;
    }
    // A 250 Hz loop is not a 250 Hz voltmeter. Time only completed ADC
    // windows; the last cached low reading cannot finish the interval.
    if (s->low && b.sampled_ms - s->low_since >= LOW_CONFIRM_MS) {
        if (s->report.phase < DRIVE_TRACK) return D_LOW;
        s->report.reason = D_LOW; // latched descent; recovery cannot cancel it
    }
    return D_OK;
}

static void set_duty(DriveReport *r, const DriveProfile *c, Allocation a, float ramp)
{
    // Keep the full signed vector in the calibrated interval, without adding
    // a second channel permutation. The ramp scales the entire demand.
    uint32_t up = c->ceiling - c->hover, down = c->hover - c->idle;
    float span = (float)(up < down ? up : down);
    for (int i = 0; i < 4; ++i) {
        float v = ramp * ((float)c->hover + span * a.delta[i]);
        r->duty[i] = (uint32_t)(v + .5f);
    }
}

static void begin_landing(Drive *s, float z, uint32_t now)
{
    enter(s, DRIVE_LAND, now);
    s->land_target = z;
}

static void request_takeoff(Drive *s, const Remote *rc, uint32_t now, float z)
{
    if (rc->valid != s->last_seq && !rc->keys && neutral(rc->sticks.lift)) s->released = true;
    if (gesture(s, rc, s->released && !rc->keys && rc->sticks.lift >= 65, 200)) {
        enter(s, DRIVE_RAMP, now);
        s->ground = z;
    }
}

static unsigned launch_guard(const Remote *rc, const Pipeline *p, uint32_t now, bool running)
{
    if (running && now - rc->last_ms > FRAME_FRESH_MS) return D_LINK;
    if (p->attitude.R[2][2] < .966f) return D_TILT;
    if (!centered_axes(rc->sticks)) return D_ABORT;
    return D_OK;
}

static unsigned update_phase(Drive *s, Remote *rc, Pipeline *p, uint32_t now,
                             float dt)
{
    Sticks x = rc->sticks;
    float z = p->vertical.z;
    if (s->report.phase == DRIVE_OFF) {
        enter(s, DRIVE_WAIT, now);
        s->report.reason = D_OK;
        s->last_seq = rc->valid;
    }

    unsigned elapsed = now - s->since;
    if (s->report.phase == DRIVE_WAIT) {
        if (elapsed >= 5000u) return D_TIMEOUT;
        unsigned reason = launch_guard(rc, p, now, false);
        if (reason) return reason;
        request_takeoff(s, rc, now, z);
        rc->target.height_m = z;
    } else if (s->report.phase == DRIVE_RAMP) {
        unsigned reason = launch_guard(rc, p, now, true);
        if (reason) return reason;
        rc->target.height_m = z;
        if (x.lift < 60) return D_ABORT;
        if (elapsed >= 1000) {
            enter(s, DRIVE_LIFT, now);
        }
    } else if (s->report.phase == DRIVE_LIFT) {
        if (p->vertical.vz > .10f) s->climbed = true;
        if (s->climbed && z - s->ground > .15f) enter(s, DRIVE_TRACK, now);
        else if (elapsed >= 2000u || x.lift < 45) {
            if (now - rc->last_ms > FRAME_FRESH_MS) return D_LINK;
            return elapsed >= 2000u ? D_NO_LIFT : D_ABORT;
        }
        if (rc->target.height_m > z + .35f) rc->target.height_m = z + .35f;
    } else if (s->report.phase != DRIVE_TRACK && s->report.phase != DRIVE_LAND) return D_ABORT;
    if (s->report.phase == DRIVE_TRACK &&
        (s->report.reason == D_LOW || gesture(s, rc, x.lift <= 5, 500)))
        begin_landing(s, z, now);
    if (s->report.phase == DRIVE_LAND) {
        s->land_target -= .3f * dt;
        if (s->land_target < z - .45f) s->land_target = z - .45f;
        rc->target.height_m = s->land_target;
    }
    return D_OK;
}

static unsigned lock_reason(const Remote *rc, const Pipeline *p)
{
    if (!p->attitude_valid || !p->height_valid || !p->control_valid) return D_ESTIMATE;
    if (rc->state != RC_ACTIVE) return D_LINK;
    if (p->attitude.R[2][2] < .64278761f) return D_TILT;
    return D_ABORT;
}

static bool ground_contact(const Drive *s, const Pipeline *p)
{
    return p->vertical.z <= s->ground + .12f && fabsf(p->vertical.vz) < .08f &&
           p->attitude.R[2][2] > .966f && p->output.thrust_delta < -.2f && p->vertical.age < .15f;
}

Allocation drive_tick(Drive *s, const DriveProfile *c, DriveBattery b, Remote *rc, Pipeline *p,
                      uint32_t now, float dt, const Sample *imu, bool fresh, float pa)
{
    s->report.live = FW_AUTO;
    for (int i = 0; i < 4; ++i) s->report.duty[i] = 0;

    unsigned reason = power_check(s, c, b, now);
    if (s->report.phase != DRIVE_OFF && (now - s->last_tick > 12 || !(dt > 0 && dt <= .012f)))
        reason = D_TIMING;
    s->last_tick = now;

    remote_update(rc, p, now, dt);
    if (!reason && rc->safety == RC_ARMED) reason = update_phase(s, rc, p, now, dt);
    if (reason) drive_stop(s, rc, p, reason);

    bool steer = s->report.phase != DRIVE_WAIT && s->report.phase != DRIVE_LAND;
    remote_rotation(rc, p, dt, steer ? 1.f : 0.f);
    Allocation a = control_apply(rc, p, dt, imu, fresh, pa, rc->target);
    if (rc->safety != RC_ARMED) {
        if (s->report.phase != DRIVE_OFF) drive_stop(s, rc, p, lock_reason(rc, p));
        return (Allocation){0};
    }
    if (s->report.phase == DRIVE_WAIT) {
        cascade_reset(&p->pid);
        p->output = (ControlOut){0};
        return (Allocation){.scale = 1.f};
    }

    if (s->report.phase == DRIVE_RAMP) {
        // No ground windup, but keep the filtered gyro slopes across ticks.
        // A full reset here disables rate damping for the whole ramp.
        p->pid.x.integral = p->pid.y.integral = p->pid.z.integral = 0.f;
        p->pid.vertical.integral = 0.f;
    }
    if (s->report.phase == DRIVE_LAND) {
        if (!ground_contact(s, p))
            s->resting = false;
        else if (!s->resting) {
            s->resting = true;
            s->rest_since = now;
        } else if (now - s->rest_since >= 800) {
            drive_stop(s, rc, p, D_LANDED);
            return (Allocation){0};
        }
    }

    float ramp = s->report.phase == DRIVE_RAMP ? (now - s->since) * .001f : 1.f;
    set_duty(&s->report, c, a, ramp);
    return a;
}
