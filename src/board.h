#pragma once
#include "config.h"
#include <stdbool.h>
#include <stdint.h>

void motors_init(void);
void motors_off(void);
bool motors_apply(const uint32_t duty[4], uint32_t ceiling);
void motors_timeout_tick(void);
void leds_init(void);
void leds_status_write(bool led1, bool led2, bool led3, bool led4);
void watchdog_init(void);
void watchdog_feed(void);

