#pragma once
#include "attitude.h"

typedef struct {
    float z, vz;          // relative height (m), velocity (m/s), up positive
    float bias, az;       // vertical accel bias and corrected acceleration (m/s^2)
    float baro_z, p0;     // last accepted baro height (m), reference (Pa)
    float age;            // seconds since last accepted pressure
    uint32_t rejected;    // invalid or gated fresh pressures
    float zz, zv, zb, vv, vb, bb; // upper triangle of P for [z, vz, bias]
    float ref_sum, candidate_z, candidate_age;
    float baro_residual;  // signed, persistent height innovation (m); not an output filter
    float lateral;        // 0..1: measured lateral maneuver, for pressure weighting only
    float recenter;       // 0..1: temporary pressure downweighting requested by altitude hold
    uint8_t ref_count, confirmations;
} Vertical;

// Start stationary. Zero initialization is equivalent to reset. The 16th
// fresh pressure establishes z=0. No pressure is consumed when fresh=false.
// Returns false before alignment, on invalid IMU/time, or after 0.5 s
// without an accepted pressure. Reacquisition keeps the same reference.
void vertical_reset(Vertical *s);
bool vertical_step(Vertical *s, const Attitude *att, Vec accel_g, float dt_s,
                   bool fresh, float press_pa);
