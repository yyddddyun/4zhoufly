#pragma once
#include "attitude.h"

// At most two length-prefixed 32-byte RF payloads. Not NUL terminated.
#define ESTIMATE_LINE_CAPACITY 62u
uint32_t telemetry_encode(uint8_t line[ESTIMATE_LINE_CAPACITY], Quat q, float z, float vz);
