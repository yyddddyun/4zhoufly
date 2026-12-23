#pragma once
#include "drive.h"

// Bits 0..3 are LED1..4. Called only when the manual build is locked;
// ESTOP and a new arming hold have their own indications.
static inline unsigned drive_fault_mask(unsigned reason)
{
    switch (reason) {
    case D_NO_LIFT: return 1;
    case D_LINK: return 2;
    case D_ESTIMATE: return 4;
    case D_TILT: return 8;
    case D_TIMEOUT: return 1|2;
    case D_VBAT: return 4|8;
    case D_TIMING: return 1|4;
    case D_OUTPUT: return 2|8;
    case D_ABORT: return 1|8;
    case D_LOW: return 15;
    default: return 0;
    }
}

static inline unsigned drive_fault_lights(unsigned reason, uint32_t ms)
{
    unsigned t=ms%1200u;
    bool on=reason==D_LOW ? (t<200u || (t>=300u && t<500u)) : ms%800u<400u;
    return on ? drive_fault_mask(reason) : 0;
}

// Separate from the live 364-byte SWD snapshot. Duty/phase are from the
// last command, not the zeroed state published after a stop.
typedef struct {
    uint32_t ms, phase_before, reason, mv, adc_status, adc_age_ms;
    uint32_t rc_age_ms, lift, keys;
    float z, vz, baro_age, cos_tilt;
    uint32_t duty[4];
} DriveEvent;
typedef struct {
    DriveEvent landing, stop;
} DriveEvents;

static inline void drive_record(volatile DriveEvents *events, const DriveReport *before,
                                const DriveReport *after, DriveBattery b, const Remote *rc,
                                const Pipeline *p, uint32_t now)
{
    if (before->phase==DRIVE_OFF) {
        if (after->phase==DRIVE_WAIT) *events=(DriveEvents){0};
        return;
    }
    bool stop=after->phase==DRIVE_OFF;
    if (!stop && (after->phase!=DRIVE_LAND || before->phase==DRIVE_LAND)) return;
    volatile DriveEvent *dst=stop ? &events->stop : &events->landing;
    *dst=(DriveEvent){.ms=now, .phase_before=before->phase, .reason=after->reason,
        .mv=b.reading.mv, .adc_status=b.reading.status, .adc_age_ms=now-b.sampled_ms,
        .rc_age_ms=now-rc->last_ms, .lift=rc->sticks.lift, .keys=rc->keys,
        .z=p->vertical.z, .vz=p->vertical.vz, .baro_age=p->vertical.age,
        .cos_tilt=p->attitude.R[2][2],
        .duty={before->duty[0],before->duty[1],before->duty[2],before->duty[3]}};
}
