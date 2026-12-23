#pragma once
#include "drive.h"

enum {
    BENCH_CALIBRATED = 1u, BENCH_SPL06 = 2u, BENCH_ATTITUDE = 4u,
    BENCH_HEIGHT = 8u, BENCH_CONTROL = 16u, BENCH_GROUND = 32u
};

// SWD ABI: little endian, 32-bit words; matching nonzero sequence numbers
// at both ends identify a coherent snapshot. See tools/read_stlink.ps1.
typedef struct {
    uint32_t seq, magic, flags, uptime_ms, loops, dt_us, work_us, max_us, overruns;
    uint32_t init_errors, cal_retries, imu_errors, baro_errors, baro_samples;
    uint32_t baro_addr, baro_id, rejected, att_errors;
    Vec gyro_bias_dps;
    Sample imu;
    Attitude att;
    float pressure_pa, temp_c, p0, baro_z, az, bias, z, vz, age;
    ControlOut control;
    uint32_t rc_state, rc_valid, rc_rejected, rc_age_ms;
    uint32_t rc_lift, rc_yaw, rc_pitch, rc_roll;
    Quat target_q;
    float target_height_m;
    uint32_t rc_safety, rc_keys, rc_hold_ms;
#if MANUAL_THROTTLE
    uint32_t reserved[4]; // Retain the SWD layout without an ADC dependency.
#else
    BatteryReading battery;
#endif
    Allocation mix;
    DriveReport drive;
    uint32_t end_seq;
} BenchDebug;
#define BENCH_MAGIC 0x54464306u
_Static_assert(sizeof(BenchDebug) == 91u * 4u, "SWD snapshot ABI");
extern volatile BenchDebug g_bench_debug;
