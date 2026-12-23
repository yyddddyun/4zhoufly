#pragma once

// Bench starting values only. Roll/pitch: deg/s. Yaw PID: rad/s. Vertical speed: m/s.
// PID output: normalized correction [-1,1], not a PWM command.
typedef struct {
    float kp, ki, kd, tau_s, i_limit;
} Gains;

static const float yaw_stick_dps = 240.0f; // manual full-stick heading slew (deg/s), not a PID gain
static const float attitude_p = 12.0f; // roll/pitch outer P (1/s)
static const float yaw_p = 12.0f;      // yaw outer P (1/s), separate from yaw_pid
static const float height_p = 1.25f;   // 1/s, relative height -> climb rate

// Manual height control only. Set a term to zero to disable it.
static const float vz_release_per_s = 2.2f; // climb release: max duty drop 8.8 permille per 4 ms
static const float vz_brake_ff = 0.120f;  // duty per m/s of down-stick release (+40 permille max)
static const float xy_vz_lead_s = 0.015f; // vertical velocity preview during lateral motion (+/-20 permille)

// D tau in seconds: 0.006 filters the rate derivative only, not P or I.
//                               P         I         D         D tau    I clamp
static const Gains roll_pid  = {0.0027f, 0.0005f, 0.00005f, 0.002f, 0.0025f};
static const Gains pitch_pid = {0.0030f, 0.0005f, 0.00004f, 0.002f, 0.0025f};
static const Gains yaw_pid   = {0.9960f, 0.0400f, 0.00004f, 0.002f, 0.0200f}; // hold trim: +/-20 permille
static const Gains vz_pid    = {0.8800f, 0.3000f, 0.0000650f, 0.0000f, 0.20f}; // hold trim: +/-200 permille
