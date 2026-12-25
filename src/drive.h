#pragma once
#include "control_tick.h"
#include "config.h"
#if !MANUAL_THROTTLE
#include "battery.h"
#endif

// SWD fields: live is the firmware variant, phase is runtime state,
// reason is the event code. Keep these numeric IDs stable for read_stlink.ps1.
enum { FW_LOCKED = 0, FW_AUTO = 1, FW_MOTOR_CHECK = 2, FW_MANUAL = 4 };

enum {
    D_OK,
    D_PROFILE,
    D_VBAT,
    D_LOW,
    D_TIMEOUT,
    D_ABORT,
    D_LANDED,
    D_OUTPUT,
    D_TIMING,
    D_NO_LIFT,
    D_LINK,
    D_ESTIMATE,
    D_TILT
};
typedef struct {
    uint32_t live, phase, reason, duty[4]; // duty is already in M1..M4 order
} DriveReport;
#if MANUAL_THROTTLE
// RC safety is the only motor permission. These are continuous control memories.
typedef struct {
    DriveReport report;
    uint32_t last_tick, land_since_ms;
    float collective, trim; // applied common duty (before attitude) and hover base, permille
    float ground_m;         // pre-lift reference, independent of the hold target
    bool ground_valid;
    bool lift_started;      // first push out of the deadband
    bool speed_requested;   // 20% crossed; retained until disarm
    bool handoff;           // only while common duty catches the new controller
    bool climb_release;     // transient downward slew only, never delays adding duty
    float brake_mps;        // recent reduction of requested descent speed
    float move_az;          // filtered world-up acceleration during lateral motion
    float lean_s;           // continuous commanded tilt in settled altitude hold
    float recenter_s;       // time left to ease pressure back in after stick release
    float yaw_release;      // signed temporary heading correction limit, duty fraction
#if RF_PID_TRACE && RF_PID_HEIGHT
    // Observations only. Preserve this tick's values before clamping / I rollback.
    struct { float base_pm, used_i, pid, request; } height_trace;
#endif
} Drive;

void drive_stop(Drive *s, Remote *rc, Pipeline *p, uint32_t reason);
Allocation drive_tick(Drive *s, Remote *rc, Pipeline *p, uint32_t now, float dt,
                      const Sample *imu, bool fresh, float pa);
#else
// Only the optional automatic and single-motor builds use battery samples.
enum { DRIVE_OFF, DRIVE_WAIT, DRIVE_RAMP, DRIVE_LIFT, DRIVE_TRACK, DRIVE_LAND };
typedef struct {
    BatteryReading reading;
    uint32_t sampled_ms;
} DriveBattery;
typedef struct {
    uint32_t idle, hover, ceiling;
    uint32_t cutoff_mv, land_mv, arm_mv, max_mv;
} DriveProfile;
typedef struct {
    DriveReport report;
    uint32_t since, last_tick, last_frame, last_seq, held_since, low_since, rest_since;
    bool released, holding, low, resting, climbed;
    float ground, land_target;
} Drive;

bool drive_profile_ok(const DriveProfile *cfg);
void drive_stop(Drive *s, Remote *rc, Pipeline *p, uint32_t reason);
Allocation drive_tick(Drive *s, const DriveProfile *cfg, DriveBattery bat, Remote *rc, Pipeline *p,
                      uint32_t now, float dt, const Sample *imu, bool fresh, float pa);
#endif
