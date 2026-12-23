#pragma once
#include <stdint.h>

void time_init(void);
uint32_t time_cycles_per_us(void);
uint32_t time_cycles(void);
void time_advance(uint32_t *last_cycles, uint32_t *subcycles, uint32_t *now_us);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

