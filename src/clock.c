#include "clock.h"
#include "main.h"

/*
 * SystemClock_Config() in CubeMX-generated main.c configures the HSE/PLL.
 * This module only enables the DWT cycle counter for the 250 Hz scheduler and
 * short software delays used by the bit-banged I2C and nRF24 drivers.
 */
static uint32_t s_cycles_per_us = 72u;

void time_init(void)
{
    SystemCoreClockUpdate();
    uint32_t mhz = SystemCoreClock / 1000000u;
    s_cycles_per_us = (mhz == 0u) ? 8u : mhz;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
}

uint32_t time_cycles_per_us(void)
{
    return s_cycles_per_us;
}

uint32_t time_cycles(void)
{
    return DWT->CYCCNT;
}

void time_advance(uint32_t *last_cycles, uint32_t *subcycles, uint32_t *now_us)
{
    uint32_t c = DWT->CYCCNT;
    uint32_t delta = c - *last_cycles;
    *last_cycles = c;

    uint32_t cps = s_cycles_per_us;
    uint64_t total = (uint64_t)delta + (uint64_t)*subcycles;
    *now_us += (uint32_t)(total / cps);
    *subcycles = (uint32_t)(total % cps);
}

void delay_us(uint32_t us)
{
    if (us == 0u) {
        return;
    }
    uint32_t start = DWT->CYCCNT;
    uint32_t wait = us * s_cycles_per_us;
    while ((uint32_t)(DWT->CYCCNT - start) < wait) {
        __asm volatile("nop");
    }
}

void delay_ms(uint32_t ms)
{
    while (ms-- != 0u) {
        delay_us(1000u);
    }
}

