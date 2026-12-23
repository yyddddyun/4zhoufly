#pragma once
#include <stdint.h>
#include "pipeline.h"

void pid_capture_tick(const Pipeline *p, Vec gyro, uint32_t dt_us, bool permitted);
