#pragma once
#include <stdint.h>
#include <stdbool.h>

void uart_init(void);
void uart_write_all(const uint8_t *data, uint32_t len);
void uart_puts_all(const char *s);
void uart_put_u32_all(uint32_t value);
void uart_put_i32_all(int32_t value);
void uart_service(void);
bool uart1_read_byte(uint8_t *out);

