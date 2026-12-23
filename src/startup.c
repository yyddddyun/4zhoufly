#include <stdint.h>

extern void __main(void);

void Default_Handler(void);
void Reset_Handler(void);
__attribute__((weak)) void SystemInit(void) {}
void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
void USART1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void USART3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

__attribute__((noreturn))
void Default_Handler(void)
{
    /* Request a reset through AIRCR; the reset returns all pins to input. */
    *(volatile uint32_t *)0xE000ED0Cu = 0x05FA0004u;
    __asm volatile("dsb sy" ::: "memory");
    for (;;) {
        __asm volatile("nop");
    }
}

__attribute__((noreturn))
void Reset_Handler(void)
{
    SystemInit();
    __main();
    for (;;) {
        __asm volatile("nop");
    }
}

#define D ((uint32_t)Default_Handler)

/*
 * STM32F103C8T6 vector table, 59 words total: initial stack pointer,
 * 15 Cortex-M3 system exceptions, and 43 maskable peripheral interrupts.
 * The initial SP is the top of the 20 KiB SRAM.
 */
__attribute__((used, section("RESET")))
const uint32_t g_vectors[] = {
    0x20005000u, (uint32_t)Reset_Handler,
    D, D, D, D, D, 0u, 0u, 0u, 0u, D, D, 0u, D, (uint32_t)SysTick_Handler,
    /* IRQ 0..15 */
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    /* IRQ 16..31 */
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    /* IRQ 32..42 */
    D, D, D, D, D, (uint32_t)USART1_IRQHandler, D, (uint32_t)USART3_IRQHandler, D, D, D
};

