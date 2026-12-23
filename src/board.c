#include "board.h"
#include "main.h"
#include "tim.h"

// TIM2 / PA0..3 belong exclusively to drive_pwm.c, never the legacy FC mixer.

void leds_init(void)
{
#if ENABLE_LEDS
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0u);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0u);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0u);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0u);
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); /* PA6 = LEDPWM1 */
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); /* PA7 = LEDPWM2 */
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3); /* PB0 = LEDPWM3 */
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4); /* PB1 = LEDPWM4 */
#else
    /* No LED drive unless explicitly enabled (avoids unprotected LED current). */
    TIM3->CCER = 0u;
    TIM3->CR1 &= ~TIM_CR1_CEN;
    GPIOA->BSRR = ((uint32_t)(GPIO_PIN_6 | GPIO_PIN_7)) << 16;
    GPIOB->BSRR = ((uint32_t)(GPIO_PIN_0 | GPIO_PIN_1)) << 16;
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &gpio);
#endif
}

/*
 * Debug/status indication:
 *   LEDPWM1 (PA6)  = heartbeat
 *   LEDPWM2 (PA7)  = calibrated IMU and valid attitude
 *   LEDPWM3 (PB0)  = recent barometer sample
 *   LEDPWM4 (PB1)  = height and control valid (not an arming indicator)
 */
void leds_status_write(bool led1, bool led2, bool led3, bool led4)
{
#if ENABLE_LEDS
    _Static_assert(STATUS_LED_ON <= 1000u, "LED duty must be in permille");
    const uint32_t on = (htim3.Init.Period + 1u) * STATUS_LED_ON / 1000u;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, led1 ? on : 0u);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, led2 ? on : 0u);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, led3 ? on : 0u);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, led4 ? on : 0u);
#else
    (void)led1;
    (void)led2;
    (void)led3;
    (void)led4;
#endif
}

void watchdog_init(void)
{
#if ENABLE_IWDG
    /*
     * STM32F103C8 medium density has no IWDG debug-freeze control; use a
     * build with TOYFC_ENABLE_IWDG=OFF when halting in a debugger.
     * Start first so LSI is running, then program the nominal ~200 ms period.
     */
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 3u;       /* LSI / 32 */
    IWDG->RLR = 249u;    /* nominal ~200 ms at LSI=40 kHz */
    while ((IWDG->SR & 0x3u) != 0u) {
        __asm volatile("nop");
    }
    IWDG->KR = 0xAAAAu;
#endif
}

void watchdog_feed(void)
{
#if ENABLE_IWDG
    IWDG->KR = 0xAAAAu;
#endif
}

