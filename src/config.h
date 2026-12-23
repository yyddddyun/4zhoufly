#pragma once

// Board and build settings. No motor output by default.
// Controller gains: pid_tuning.h. Manual PWM limits: profiles/manual_1s.json.
#ifndef ENABLE_MOTORS
#define ENABLE_MOTORS 0
#endif
#ifndef ENABLE_LEDS
#define ENABLE_LEDS 0
#endif
#ifndef ENABLE_IWDG
#define ENABLE_IWDG 1
#endif
#ifndef RC_SOURCE_UART
#define RC_SOURCE_UART 0
#endif
#ifndef RF_TELEMETRY
#define RF_TELEMETRY 0
#endif
// Record in RAM, download only after disarm. 0: legacy FireWater.
#ifndef RF_PID_TRACE
#define RF_PID_TRACE (RF_TELEMETRY && MANUAL_THROTTLE)
#endif
// Same buffer / radio / PC receiver. 1: height at 50 Hz; 0: attitude at 250 Hz.
#ifndef RF_PID_HEIGHT
#define RF_PID_HEIGHT 1
#endif
#ifndef MOTOR_TEST
#define MOTOR_TEST 0
#endif
#ifndef PROPS_OFF_CHECK
#define PROPS_OFF_CHECK 0
#endif
#ifndef MANUAL_THROTTLE
#define MANUAL_THROTTLE 0
#endif
#if MANUAL_THROTTLE && (!ENABLE_MOTORS || PROPS_OFF_CHECK || !defined(DRIVE_idle) || !defined(DRIVE_ceiling))
#error "Manual collective requires duty limits and exclusive control"
#endif
#if PROPS_OFF_CHECK && (!ENABLE_MOTORS || defined(DRIVE_idle) || defined(DRIVE_ceiling) || defined(DRIVE_hover))
#error "Single-channel check and flight profile must never coexist"
#endif

#if RF_TELEMETRY && RC_SOURCE_UART
#error "Use nRF for both RC and telemetry, not UART"
#endif
#if RF_TELEMETRY && MOTOR_TEST
#error "RF_TELEMETRY cannot be combined with MOTOR_TEST"
#endif

/*
 * This board, M1/M2 forward: sensor +X points right, +Y forward, +Z up.
 * Four tilt holds verified on 2026-12-16. Apply to both accel and gyro
 * after sensor-frame bias removal. Body FLU = (sensor Y, -X, Z).
 *
 * The constants must form a signed permutation matrix. Keep the determinant
 * +1 so that the frame remains right-handed.
 */
#define IMU_M00 (0.0f)
#define IMU_M01 (+1.0f)
#define IMU_M02 (0.0f)
#define IMU_M10 (-1.0f)
#define IMU_M11 (0.0f)
#define IMU_M12 (0.0f)
#define IMU_M20 (0.0f)
#define IMU_M21 (0.0f)
#define IMU_M22 (+1.0f)

/* This board, sensor frame, in g. Static tabletop mean minus (0,0,1).
 * Keep fixed across resets: an arbitrary boot pose is not a level reference.
 * Set all three to zero before recording a new single-position reference. */
#define IMU_ACCEL_BIAS_X_G (-0.04570f)
#define IMU_ACCEL_BIAS_Y_G (+0.00897f)
#define IMU_ACCEL_BIAS_Z_G (+0.02918f)

/*
 * Logical motor order in control_tick.c before mapping to TIM2 channels:
 *   0 = front-left (FL), 1 = front-right (FR),
 *   2 = rear-right (RR),  3 = rear-left (RL).
 * Top view, PCB arrow forward. Values are TIM2 channel numbers minus 1.
 * Front: M2 CW  | M1 CCW
 * Rear:  M3 CCW | M4 CW
 */
#define MOTOR_PIN_FL 1  /* MOTOR2, PA1 */
#define MOTOR_PIN_FR 0  /* MOTOR1, PA0 */
#define MOTOR_PIN_RR 3  /* MOTOR4, PA3 */
#define MOTOR_PIN_RL 2  /* MOTOR3, PA2 */

// Shared timing. The radio format is defined in rc_packet.h, not here.
#define CONTROL_HZ 250u
#define LOOP_US (1000000u / CONTROL_HZ)
#define RX_TIMEOUT_US 150000u
#define PWM_COUNTS 1800u             /* Motor TIM2: ARR=1799, 72 MHz / 1800 = 40 kHz */
#define STATUS_LED_ON 250u           /* status LED PWM duty (25%); raise if too dim */
