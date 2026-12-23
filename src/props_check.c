#include "props_check.h"
#include "config.h"

#if !PROPS_OFF_CHECK
#error "This source is for the isolated props-off build only"
#endif

enum { DEAD_ZONE=5, START_TRAVEL=20 };

void check_stop(PropsCheck *s, DriveReport *out, Remote *rc, Pipeline *p, unsigned reason)
{
    *s=(PropsCheck){0};
    *out=(DriveReport){.live=FW_MOTOR_CHECK,.reason=reason};
    remote_disarm(rc,p);
}

void check_step(PropsCheck *s, DriveReport *out, Remote *rc, Pipeline *p,
                DriveBattery b, uint32_t now, float dt)
{
    // This path never consumes torque/thrust or flight-profile settings.
    unsigned event=out->reason;
    *out=(DriveReport){.live=FW_MOTOR_CHECK,.reason=event};
    Sticks x=rc->sticks;
    if (b.reading.status!=VBAT_MEASURED || now-b.sampled_ms>250 ||
        b.reading.mv<3700 || b.reading.mv>4250) {
        check_stop(s,out,rc,p,D_VBAT);
        return;
    }
    if (rc->safety!=RC_ARMED) {
        if (s->waiting) check_stop(s,out,rc,p,D_ABORT);
        else if (event==D_VBAT) out->reason=D_OK;
        return;
    }
    if (rc->keys!=KEY_ARM || rc->state!=RC_ACTIVE || now-rc->last_ms>=CHECK_LINK_MS ||
        !rc_sticks_valid(x) || x.yaw<40 || x.yaw>60 || x.roll<40 || x.roll>60 ||
        !(p->attitude.R[2][2]>=.966f) ||
        !p->attitude_valid || !p->height_valid || !p->control_valid) {
        check_stop(s,out,rc,p,D_ABORT);
        return;
    }
    if (!(dt>0 && dt<=.012f) || (s->waiting && now-s->last_tick>12)) {
        check_stop(s,out,rc,p,D_TIMING);
        return;
    }
    if (!s->waiting) {
        s->waiting=true;
        s->since=now;
    }
    unsigned elapsed=now-s->last_tick;
    s->last_tick=now;
    if (now-s->since>=10000 || (s->motor && now-s->started>=3000)) {
        check_stop(s,out,rc,p,D_TIMEOUT);
        return;
    }
    out->phase=1; // waiting with no output
    out->reason=D_OK;
    // Mode 2: left vertical +/- = M1/M2, right vertical +/- = M3/M4.
    // One gesture per hold. Never switch motors on a reversal or mixed input.
    unsigned left=x.lift>=50 ? x.lift-50 : 50-x.lift;
    unsigned right=x.pitch>=50 ? x.pitch-50 : 50-x.pitch;
    bool use_left=left>DEAD_ZONE, use_right=right>DEAD_ZONE;
    if (use_left && use_right) {
        check_stop(s,out,rc,p,D_ABORT);
        return;
    }
    unsigned travel=use_left ? left : right;
    unsigned m=use_left ? (x.lift>50 ? 1u : 2u) : (x.pitch>50 ? 3u : 4u);
    if (!s->motor) {
        if (travel<START_TRAVEL) return;
        s->motor=m;
        s->started=now;
        elapsed=0;
    } else if (travel<=DEAD_ZONE || m!=s->motor) {
        check_stop(s,out,rc,p,D_ABORT);
        return;
    }
    out->phase=m+1;
    unsigned requested=(travel-DEAD_ZONE)*CHECK_CAP/(50u-DEAD_ZONE);
    unsigned limit=(now-s->started)/10u; // first 1.5 seconds: at most +10%/s
    if (requested>limit) requested=limit;
    if (requested>s->duty+elapsed) requested=s->duty+elapsed;
    s->duty=requested;
    out->duty[m-1]=requested;
}
