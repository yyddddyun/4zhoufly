#pragma once
// Historical v1 only. Not part of ToyFC firmware; see src/pid_tuning.h for current gains.
#include "../src/config.h"

/*
 * Radio protocol. Both ends must use the same values.
 * Packet: A5 51 seq throttle roll pitch yaw arm crc8, 9 bytes total.
 * throttle: 0..100, roll/pitch/yaw: -100..100 (int8), arm: 0 or 1.
 * CRC-8 is polynomial 0x07 over the first 8 bytes.
 */
#define PACKET_SIZE 9
#define RF_CHANNEL 76
#define RF_ADDRESS {0x54, 0x46, 0x43, 0x38, 0x37}
#define RF_TELEMETRY_PERIOD_US 100000u /* 10 Hz FireWater sensor stream */
#define RF_IMU_COLUMNS 6 /* 6: gyro + accel, 3: gyro, 8: legacy scaled output */
#define ARM_HOLD_US 1000000u

/*
 * Starting control gains for a small, low-inertia brushed quadcopter.
 * These are conservative starting points, not guaranteed flight-tuned gains.
 */
#define ANGLE_P 4.0f                 /* outer angle error -> deg/s */
#define MAX_TILT_DEG 20.0f
#define ROLL_PITCH_RATE_KP 0.0016f   /* rate error -> normalized torque */
#define ROLL_PITCH_RATE_KI 0.0009f
#define YAW_RATE_MAX_DPS 90.0f
#define YAW_RATE_KP 0.0012f
#define YAW_RATE_KI 0.0006f
#define RATE_INTEGRAL_LIMIT 0.05f
#define RATE_OUTPUT_LIMIT 0.16f
#define MAX_THROTTLE 0.70f           /* reserves 10% headroom for control */
#define MAX_OUTPUT 0.80f             /* maximum individual motor duty */
#define IMU_FILTER_TAU_S 0.35f
#define IMU_MAX_ABS_G 5.0f
#define IMU_MAX_ABS_GYRO_DPS 480.0f
#define IMU_TILT_LIMIT_DEG 50.0f
#define IMU_ARM_Z_MIN 0.85f

