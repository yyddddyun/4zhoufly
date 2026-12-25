#include "drive.h"
#include "pid_tuning.h"
#include <math.h>

// MANUAL_1S only. The controller has no ADC input, launch timer or landing sequencer.
#ifndef DRIVE_armed_idle_permille
#define DRIVE_armed_idle_permille 0
#endif
enum { FLOOR = DRIVE_idle, CEILING = DRIVE_ceiling, SPIN = DRIVE_armed_idle_permille,
       HOLD_BASE = DRIVE_hold_base_permille,
       HOLD_MIN = 100, HOLD_MAX = 800 }; // closed-loop B + H, before attitude mixing (permille)
_Static_assert(FLOOR >= 0 && FLOOR < CEILING && CEILING <= 1000, "bad PWM envelope");
_Static_assert(SPIN == 0 || (SPIN >= FLOOR && SPIN <= 100 && SPIN < CEILING), "bad idle");
_Static_assert(HOLD_BASE > SPIN && HOLD_BASE > FLOOR && HOLD_BASE < CEILING, "bad hold base");
_Static_assert(FLOOR < HOLD_MIN && HOLD_MIN < HOLD_BASE, "descent reserve must be below hover");
_Static_assert(HOLD_BASE < HOLD_MAX && HOLD_MAX <= CEILING, "hold ceiling must allow climb");

// Normalized up-stick after the deadband: (64 - 55) / 45 = 20%.
static const float speed_entry = .20f;
static const float handoff_permille_per_s = 2000.f; // 8/1000 per 4 ms, only during transfer
static const float yaw_release_per_s = 8.f; // recover 32/1000 of yaw margin per 4 ms
static const float manual_headroom = .10f * (CEILING - FLOOR); // manual fallback only
static const float tilt_fade_cos = .70710678f; // start limiting collective above 45 degrees

// Landing confirmation only. These thresholds never change the PID or PWM demand.
enum { LAND_HOLD_MS = 3000, LAND_MAX_LIFT_CH = 30 };
static const float land_max_vz_mps = 0.15f;
static const float land_height_band_m = 0.30f;
static const float land_max_rate_dps = 5.f;

static float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

void drive_stop(Drive *s, Remote *rc, Pipeline *p, uint32_t reason)
{
    remote_disarm(rc, p); // preserves a latched emergency
    p->vertical.recenter = 0.f;
    *s = (Drive){.report = {.live = FW_MANUAL, .reason = reason}};
}

// At constant horizontal speed the accelerometer alone may not detect motion.
// Use the last measured tilt and the current stick edge BEFORE fusing pressure.
// Only reduce pressure weight briefly. Never change the held height or PWM here.
static void update_recenter(Drive *s, const Remote *rc, Pipeline *p, float lift, float dt)
{
    const float cos5 = .9961947f;
    const float confirm_s = .080f, settle_s = .400f, fade_s = .200f;
    if (rc->safety != RC_ARMED || !rc->tracking_height || lift != 0.f ||
        s->handoff || s->climb_release || !p->height_valid || p->vertical.age > .15f ||
        p->attitude.R[2][2] < tilt_fade_cos) {
        s->lean_s = s->recenter_s = 0.f;
    } else {
        s->recenter_s = fmaxf(0.f, s->recenter_s - dt);
        if (stick_direction(rc->sticks.roll) || stick_direction(rc->sticks.pitch)) {
            s->lean_s = p->attitude.R[2][2] < cos5 ? fminf(confirm_s, s->lean_s + dt) : 0.f;
        } else {
            // If already off height or moving vertically, the new pressure may
            // be the recovery from an earlier disturbance. Keep full feedback.
            if (s->lean_s >= confirm_s && fabsf(p->vertical.z - rc->target.height_m) <= .05f &&
                fabsf(p->vertical.vz) <= .15f)
                s->recenter_s = settle_s + fade_s;
            s->lean_s = 0.f;
        }
    }
    p->vertical.recenter = fminf(1.f, s->recenter_s / fade_s);
}

static bool landing_contact(const Drive *s, const Remote *rc, const Pipeline *p,
                            const Sample *imu, uint32_t now)
{
    // Any attitude correction puts at least one motor above HOLD_MIN.
    // Check the common duty and measured motion, not four identical PWM values.
    if (!imu || rc->target.manual_collective || s->handoff || s->collective > HOLD_MIN + .5f ||
        rc->sticks.lift > LAND_MAX_LIFT_CH || now - rc->last_ms > 80u ||
        !s->ground_valid || !p->height_valid || p->vertical.age > .15f ||
        fabsf(p->vertical.z - s->ground_m) > land_height_band_m ||
        fabsf(p->vertical.vz) > land_max_vz_mps || p->attitude.R[2][2] < .966f)
        return false;
    Vec w = imu->g;
    return w.x*w.x + w.y*w.y + w.z*w.z <= land_max_rate_dps * land_max_rate_dps;
}

// Below the first threshold: direct duty. Then stick = speed, center = height hold.
static float lift_control(Drive *s, Remote *rc, const Pipeline *p, float lift)
{
    float stick = fmaxf(SPIN, FLOOR + (CEILING - FLOOR) * fmaxf(0.f, lift));
    // No valid height yet: keep the initial manual push direct until feedback
    // is available or the pilot returns to the centered fallback throttle.
    if (!s->trim && s->speed_requested && (p->height_valid || lift <= 0.f))
        s->trim = HOLD_BASE; // Never learn climb power as hover.

    bool feedback = s->trim > 0.f && p->height_valid;
    bool centered = feedback && lift == 0.f;
    if (centered && !rc->tracking_height)
        rc->target.height_m = p->vertical.z;
    rc->tracking_height = centered;
    rc->target.manual_collective = !feedback;
    rc->target.climb_mps = feedback ? lift : 0.f; // full stick = +/-1 m/s

    if (feedback) return s->trim;
    if (s->trim > 0.f) {
        // Without height feedback the stick directly controls duty around trim.
        return s->trim + lift * (lift > 0.f ? CEILING - s->trim : s->trim - SPIN);
    }
    // Preserve the old spring-return floor only on a manual push without
    // height: don't dip through idle on the way back from above hover.
    if (s->speed_requested && s->collective >= HOLD_BASE && stick < HOLD_BASE)
        return HOLD_BASE;
    return stick;
}

// Added to signed H before its limits and anti-windup. Never change the held altitude.
static float height_assist(Drive *s, const Remote *rc, const Pipeline *p,
                           float previous_climb, float dt)
{
    // A spring return arrives in discrete radio steps. Start braking as soon
    // as the down command eases, without differentiating a packet by loop dt.
    float climb = rc->target.climb_mps;
    if (climb > 0.f || climb < previous_climb || p->vertical.vz >= 0.f) {
        s->brake_mps = 0.f;
    } else {
        float released = climb - previous_climb;
        s->brake_mps = fminf(-p->vertical.vz, released + s->brake_mps * (.060f / (.060f + dt)));
    }
    float brake = clamp(vz_brake_ff * s->brake_mps, 0.f, .040f);
    // A decaying float can outlive the maneuver. Below half a PWM count,
    // stop suppressing lateral feedback even if vz is still slightly negative.
    if (brake < .0005f) {
        s->brake_mps = 0.f;
        brake = 0.f;
    }

    // Only in height hold: anticipate changes of vertical speed from the
    // gravity-removed world Z acceleration. Lean alone must not add throttle.
    if (!rc->tracking_height || brake > 0.f) {
        s->move_az = 0.f;
        return brake;
    }
    Quat q = rc->target.q;
    float lean = fmaxf(2.f*(q.x*q.x + q.y*q.y), 1.f - p->attitude.R[2][2]);
    float weight = clamp(lean / .01519225f, 0.f, 1.f); // 1 - cos(10 deg)
    float az = weight * clamp(p->vertical.az, -2.f, 2.f);
    s->move_az += dt / (.030f + dt) * (az - s->move_az);
    return clamp(-vz_pid.kp * xy_vz_lead_s * s->move_az, -.020f, .020f);
}

// A descent can pin a diagonal to zero. When braking opens up PWM room,
// restore only that clipped heading correction gradually, not the collective.
static float recover_yaw(Drive *s, const Remote *rc, const ControlOut *o,
                         float previous_climb, float previous_yaw, float gyro_z, float dt)
{
    float y = o->torque.z;
    float climb = rc->target.climb_mps;
    float budget = s->yaw_release;
    s->yaw_release = 0.f;
    // Do not delay pilot turns or rate braking. If the measured spin is
    // already as large as the outer-loop request, give the rate loop priority.
    if (stick_direction(rc->sticks.yaw) || climb < previous_climb ||
        y * o->rate_sp_dps.z <= 0.f || fabsf(gyro_z) >= fabsf(o->rate_sp_dps.z)) return y;

    float room = (s->collective - FLOOR) * .001f; // previous tick's lower rail
    if (previous_climb < 0.f && climb > previous_climb && s->collective < HOLD_BASE &&
        HOLD_BASE + 1000.f * o->thrust_delta > s->collective &&
        fabsf(previous_yaw) > room && previous_yaw * y > 0.f)
        budget = y < 0.f ? -room : room;

    if (budget * y <= 0.f) return y;
    float next = fabsf(budget) + yaw_release_per_s * dt;
    if (fabsf(y) <= next) return y;
    s->yaw_release = y < 0.f ? -next : next;
    return s->yaw_release;
}

// Transfer the sum (base + signed H), never the four attitude corrections.
// Takeoff/reacquisition is bidirectional. Releasing a climb only limits
// falling duty, and drops out as soon as the live request catches up.
static void update_collective(Drive *s, float requested, float ceiling, bool start, float dt)
{
    requested = clamp(requested, FLOOR, ceiling);
    // A handoff must not carry an old high duty past a falling tilt limit.
    s->collective = clamp(s->collective, FLOOR, ceiling);
    if (s->climb_release) {
        float low = s->collective - 1000.f * vz_release_per_s * dt;
        s->climb_release = requested < low;
        requested = fmaxf(requested, low);
    }
    float step = handoff_permille_per_s * dt;
    float error = requested - s->collective;
    if (start) {
        s->handoff = true;
    } else if (s->handoff && fabsf(error) > step) {
        s->collective += error > 0.f ? step : -step;
    } else {
        s->collective = requested;
        s->handoff = false;
    }
}

// Round the diagonal midpoint once, then apply the same signed difference
// both ways. Four independent roundings can invent or reverse a small yaw.
static void pair_pwm(Drive *s, const Allocation *a, unsigned i, unsigned j, float center)
{
    int mid = (int)(clamp(center, FLOOR, CEILING) + .5f);
    float diff = .5f * a->scale * (a->delta[i] - a->delta[j]);
    int step = (int)(diff + (diff < 0.f ? -.5f : .5f));
    int room = mid - FLOOR < CEILING - mid ? mid - FLOOR : CEILING - mid;
    if (step > room) step = room;
    if (step < -room) step = -room;
    s->report.duty[i] = (uint32_t)(mid + step);
    s->report.duty[j] = (uint32_t)(mid - step);
}

static void mix_pwm(Drive *s, Allocation *a, const Pipeline *p, float base,
                    bool feedback, bool transfer, float dt)
{
    // control_tick.c already computed H +/- R +/- P +/- Y. Separate H for
    // the transfer ramp; it must enter each motor exactly once.
    float h = p->output.thrust_delta;
    float high = 0.f, low = 0.f;
    for (unsigned i = 0; i < 4; ++i) {
        a->delta[i] = 1000.f * (a->delta[i] - h);
        high = fmaxf(high, a->delta[i]);
        low = fmaxf(low, -a->delta[i]);
    }

    // Preserve the tilt limit and keep a previous manual duty from bypassing
    // the collective limit on the first tick of height reacquisition.
    float fade = clamp(p->attitude.R[2][2] / tilt_fade_cos, 0.f, 1.f);
    float extra = (feedback ? HOLD_MAX : CEILING) - HOLD_BASE;
    float ceiling = fminf(CEILING, HOLD_BASE + extra * fade);
    if (!feedback) ceiling = fminf(ceiling, CEILING - fminf(high, manual_headroom));
    update_collective(s, base + 1000.f * h, ceiling, transfer, dt);

    // Direct sum unless a motor would hit a rail. Independent clipping can
    // reverse (M1+M3)-(M2+M4). A single nonnegative scale on R/P/Y preserves
    // both diagonal sums around C and all three signs, without a yaw quota.
    float c = s->collective;
    if (high > CEILING - c) a->scale = (CEILING - c) / high;
    if (low > c - FLOOR) a->scale = fminf(a->scale, (c - FLOOR) / low);
    float yaw = 1000.f * a->scale * p->output.torque.z;
    // Positive FLU yaw increases the clockwise rotors (M1/M3, top view).
    pair_pwm(s, a, MOTOR_PIN_FR, MOTOR_PIN_RL, c + yaw);
    pair_pwm(s, a, MOTOR_PIN_FL, MOTOR_PIN_RR, c - yaw);
    for (unsigned i = 0; i < 4; ++i)
        a->delta[i] = (s->report.duty[i] - base) * .001f;
}

Allocation drive_tick(Drive *s, Remote *rc, Pipeline *p, uint32_t now, float dt,
                      const Sample *imu, bool fresh, float pa)
{
    bool was_armed = s->report.phase == RC_ARMED;
    s->report.live = FW_MANUAL;
    if (was_armed && (now - s->last_tick > 12u || !(dt > 0.f && dt <= .012f)))
        drive_stop(s, rc, p, D_TIMING);
    s->last_tick = now;
    remote_update(rc, p, now, dt);
    float lift = remote_lift(rc);
    update_recenter(s, rc, p, lift, dt);

    // Estimate first: capture THIS sample's height, then run both loops once.
    pipeline_estimate(p, imu, dt, fresh, pa, rc->target.stationary_bench);
    // remote_update saw the previous sample. Require level on the release tick too.
    if (!was_armed && rc->safety == RC_ARMED && !(p->attitude.R[2][2] >= .966f))
        remote_disarm(rc, p);
    if (rc->safety == RC_ARMED && !s->lift_started && lift > 0.f) {
        s->ground_valid = p->height_valid && p->vertical.age <= .15f;
        s->ground_m = p->vertical.z;
        s->lift_started = true;
    }
    if (rc->safety == RC_ARMED && lift >= speed_entry) s->speed_requested = true;
    if (!s->speed_requested && lift <= 0.f) s->lift_started = false;
    bool idle = !s->lift_started;
    bool was_trimmed = s->trim > 0.f;
    bool was_manual = rc->target.manual_collective;
    float previous_climb = rc->target.climb_mps;
    float base = 0.f;
    remote_rotation(rc, p, dt, idle ? 0.f : 1.f);
    if (!s->speed_requested) rc->target.freeze_yaw_i = true; // idle / initial throttle ramp
    if (rc->safety == RC_ARMED) {
        if (idle) rc->target.manual_collective = true;
        else base = lift_control(s, rc, p, lift);
    }
    bool feedback = !rc->target.manual_collective;
    bool transfer = (s->trim > 0.f && !was_trimmed) || (feedback && was_manual);
    // The spring can briefly overshoot center (100 -> 43 -> 50 in the trace).
    // Only bridge that small rebound; a deliberate descent bypasses the slew.
    if (!feedback || transfer || s->handoff || vz_release_per_s <= 0.f ||
        lift < -.05f || (lift > 0.f && lift > previous_climb) ||
        p->attitude.R[2][2] < tilt_fade_cos)
        s->climb_release = false;
    else if (previous_climb > 0.f && lift < previous_climb)
        s->climb_release = true;
    rc->target.freeze_vz_i = !rc->tracking_height || transfer || s->handoff ||
                             s->climb_release || p->attitude.R[2][2] < tilt_fade_cos;
    float previous_i = p->pid.vertical.integral;
    float previous_yaw_i = p->pid.z.integral;
    float previous_yaw = p->output.torque.z;
    pipeline_control(p, imu, dt, &rc->target);
    // Limit only the closed-loop target, before attitude mixing. The initial
    // transfer can still ramp from idle; manual throttle and stops bypass it.
    float raw_h = p->output.thrust_delta;
    float raw_yaw = p->output.torque.z;
#if RF_PID_TRACE && RF_PID_HEIGHT
    s->height_trace.base_pm = base;
    s->height_trace.used_i = p->pid.vertical.integral;
    s->height_trace.pid = raw_h;
#endif
    if (rc->safety != RC_ARMED || rc->target.manual_collective || was_manual ||
        s->handoff || !p->control_valid || p->attitude.R[2][2] < tilt_fade_cos) {
        s->brake_mps = s->move_az = s->yaw_release = 0.f;
    } else {
        raw_h += height_assist(s, rc, p, previous_climb, dt);
        p->output.thrust_delta = raw_h;
        p->output.torque.z = recover_yaw(s, rc, &p->output, previous_climb, previous_yaw,
                                         imu->g.z, dt);
    }
    if (rc->safety == RC_ARMED && !rc->target.manual_collective) {
        float min_h = (HOLD_MIN - base) * .001f;
        float max_h = (HOLD_MAX - base) * .001f;
        p->output.thrust_delta = clamp(raw_h, min_h, max_h);
    }
    Allocation a = control_output(rc, p);
#if RF_PID_TRACE && RF_PID_HEIGHT
    s->height_trace.request = raw_h; // PID + feedforward, before H limits
#endif
    if (rc->safety != RC_ARMED) {
        if (s->report.phase == RC_ARMED) {
            unsigned reason = rc->state != RC_ACTIVE ? D_LINK :
                              !p->attitude_valid || !p->control_valid ? D_ESTIMATE : D_ABORT;
            drive_stop(s, rc, p, reason);
        }
        return (Allocation){0};
    }

    // phase is a readback of motor permission, not another state machine.
    s->report.phase = RC_ARMED;
    s->report.reason = D_OK;
    if (idle) {
        // No automatic move to hover after a sub-threshold nudge.
        cascade_reset(&p->pid);
        p->output = (ControlOut){0};
        s->collective = fminf(SPIN, s->collective + dt * 5.f * SPIN);
        for (unsigned i = 0; i < 4; i++) s->report.duty[i] = (uint32_t)(s->collective + .5f);
        return (Allocation){.scale = 1.f};
    }

    // Drop stale vertical corrections immediately on loss of feedback.
    if (!feedback && !was_manual) s->handoff = false;
    mix_pwm(s, &a, p, base, feedback, transfer, dt);
    float unmet_yaw = raw_yaw - a.scale * p->output.torque.z;
    if (unmet_yaw * (p->pid.z.integral - previous_yaw_i) > 0.f)
        p->pid.z.integral = previous_yaw_i;
    // Don't bank vertical integral against an output limit; allow unwinding.
    float unmet = base + 1000.f * raw_h - s->collective;
    if (feedback && unmet * (p->pid.vertical.integral - previous_i) > 0.f)
        p->pid.vertical.integral = previous_i;
    if (!landing_contact(s, rc, p, imu, now)) {
        s->land_since_ms = 0;
    } else if (!s->land_since_ms) {
        s->land_since_ms = now;
    } else if (now - s->land_since_ms >= LAND_HOLD_MS) {
        drive_stop(s, rc, p, D_LANDED);
        return (Allocation){0};
    }
    return a;
}
