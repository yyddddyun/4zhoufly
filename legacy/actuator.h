#pragma once
#include <stdint.h>
#include "flight.h"

uint16_t actuator_duty_counts(uint16_t permille);
void actuator_map_motors(const FC *fc, uint16_t hw[4]);

