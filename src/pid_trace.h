#pragma once
#include "drive.h"

enum { PID_TRACE_LINE = 31, PID_TRACE_SAMPLES = 375 };

// Call once after the motor write, before the next RC packet. Only returns
// a printable nRF payload when disarmed and not attempting to arm.
bool pid_trace_tick(uint8_t line[PID_TRACE_LINE], uint32_t tick, uint32_t dt_us,
                    const Drive *drive, const Remote *rc, const Pipeline *p,
                    Vec gyro_dps, float mix_scale);
