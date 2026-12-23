#pragma once
#include <stdbool.h>
#include <stdint.h>

/* SPA06-003 pressure output in Hz. Edit only this value: 50 (8x), 100 (4x), 200 (1x). */
#ifndef SPA_PRESSURE_HZ
#define SPA_PRESSURE_HZ 50
#endif

/* SPL06 (0x10) / SPA06-compatible (0x11). Call once after i2c_init(). Only initialization may wait for the sensor. */
bool spl06_init(void);

/* Poll every 4 ms. Both outputs are required and written only on
 * 1 (new pressure with recent temperature). 0 = not ready, -1 = error. */
int spl06_poll(float *pressure_pa, float *temp_c);

/* Cached chip ID and 7-bit I2C address; zero until initialization succeeds. */
uint8_t spl06_id(void);
uint8_t spl06_address(void);
