#pragma once
#include <stdint.h>
#include <stdbool.h>

void i2c_init(void);
bool i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *out, uint8_t len);
bool i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t value);

